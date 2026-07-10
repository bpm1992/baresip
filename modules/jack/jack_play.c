/**
 * @file jack_play.c  JACK audio driver -- player
 *
 * Copyright (C) 2010 Alfred E. Heggestad
 */
#include <string.h>
#include <re.h>
#include <rem.h>
#include <baresip.h>
#include <jack/jack.h>
#include "mod_jack.h"


/* Upper bound on how far process_handler() will self-tune
 * st->headroom_frames (see below) -- also used by start_jack() to size
 * sampv_rs/sampv_float with enough margin that the headroom request can
 * never be silently truncated by the sampc_rs clamp. */
#define JACK_PLAY_MAX_HEADROOM_FRAMES 16


struct auplay_st {
	struct auplay_prm prm;
	float *sampv;
	size_t sampc;             /* nframes * ch, at JACK engine rate */
	auplay_write_h *wh;
	void *arg;
	const char *device;

	jack_client_t *client;
	jack_port_t **portv;
	jack_nframes_t nframes;       /* JACK period size (frames), cached at open */
	jack_nframes_t engine_srate;  /* JACK engine sample rate, cached at open */

	struct auresamp *resamp;
	int16_t *sampv_lin;       /* S16LE branch: engine-rate carry buffer */
	size_t sampv_lin_size;    /* allocated samples in sampv_lin */
	float *sampv_lin_f;       /* FLOAT+resample branch: engine-rate carry buffer */
	size_t sampv_lin_f_size;  /* allocated samples in sampv_lin_f */
	int16_t *sampv_rs;        /* S16LE branch: app-rate resampler input scratch */
	size_t sampv_rs_size;     /* allocated samples in sampv_rs */
	float *sampv_float;       /* app-rate float input (AUFMT_FLOAT path only) */
	size_t sampv_float_size;
	size_t extra;             /* carry-over: valid samples at start of the
	                             active engine-rate carry buffer from the
	                             previous callback */
	float out_gain;

	/* Self-tuning request headroom (engine-rate frames). Only the RT
	 * thread writes it; it's atomic so the main-thread reporter can read
	 * a coherent value. Bumped whenever the benign zero-pad shortfall
	 * path fires, so the amount of extra input we request converges to
	 * whatever libswresample actually needs on this ratio/period-size
	 * combination instead of a fixed guess. Capped at
	 * JACK_PLAY_MAX_HEADROOM_FRAMES, which is the bound start_jack()
	 * sized sampv_rs/sampv_float against. */
	RE_ATOMIC size_t headroom_frames;

	/* Concealment on resampler error/underrun (never drop a JACK period) */
	void *last_good_buf;      /* sampc samples, same type as the active
	                             engine-rate carry buffer */
	size_t last_good_sampc;
	size_t conceal_frames;    /* consecutive concealed frames since last success */
	size_t fade_len_frames;   /* ~5ms fade-to-silence window, engine-rate */

	/* Diagnostics -- updated on the RT thread, read on the main thread */
	RE_ATOMIC size_t resamp_err_count;
	RE_ATOMIC size_t enomem_count;
	RE_ATOMIC size_t concealed_count;
	RE_ATOMIC size_t zero_fill_count;
	RE_ATOMIC size_t frames_delivered;

	struct tmr tmr;               /* main-thread stats reporting */
	size_t rep_resamp_err;
	size_t rep_enomem;
	size_t rep_concealed;
	size_t rep_zero_fill;
};


/**
 * Compute the [gain_start, gain_end) of a linear fade-to-silence ramp for
 * the next `frames` samples of concealment, based on how many frames have
 * already been concealed back-to-back.
 */
static void conceal_gain_range(struct auplay_st *st, size_t frames,
				float *gain_start, float *gain_end)
{
	size_t fade_len = st->fade_len_frames ? st->fade_len_frames : 1;
	float g0 = 1.f - (float)st->conceal_frames / (float)fade_len;
	float g1 = 1.f - (float)(st->conceal_frames + frames) / (float)fade_len;

	if (g0 < 0.f) g0 = 0.f;
	if (g0 > 1.f) g0 = 1.f;
	if (g1 < 0.f) g1 = 0.f;
	if (g1 > 1.f) g1 = 1.f;

	*gain_start = g0;
	*gain_end   = g1;
}


/* Fill a gap in the S16 engine-rate carry buffer with a repeated (and, on
 * sustained gaps, faded) copy of the last known-good period. Returns the
 * number of samples actually filled (may be less than requested at
 * startup, before the first successful period). */
static size_t conceal_fill_s16(struct auplay_st *st, int16_t *dst,
				size_t sampc_needed)
{
	const int16_t *src = st->last_good_buf;
	size_t ch = st->prm.ch;
	size_t frames = sampc_needed / ch;
	size_t avail_frames = st->last_good_sampc / ch;
	float g0, g1;
	size_t j;

	if (frames > avail_frames)
		frames = avail_frames;

	conceal_gain_range(st, frames, &g0, &g1);

	for (j = 0; j < frames; j++) {
		float t = frames > 1 ? (float)j / (float)(frames - 1) : 0.f;
		float gain = g0 + (g1 - g0) * t;
		size_t k;

		for (k = 0; k < ch; k++) {
			size_t idx = j * ch + k;
			dst[idx] = (int16_t)((float)src[idx] * gain);
		}
	}

	st->conceal_frames += frames;

	return frames * ch;
}


/* Float twin of conceal_fill_s16(), for the FLOAT+resample carry buffer. */
static size_t conceal_fill_float(struct auplay_st *st, float *dst,
				  size_t sampc_needed)
{
	const float *src = st->last_good_buf;
	size_t ch = st->prm.ch;
	size_t frames = sampc_needed / ch;
	size_t avail_frames = st->last_good_sampc / ch;
	float g0, g1;
	size_t j;

	if (frames > avail_frames)
		frames = avail_frames;

	conceal_gain_range(st, frames, &g0, &g1);

	for (j = 0; j < frames; j++) {
		float t = frames > 1 ? (float)j / (float)(frames - 1) : 0.f;
		float gain = g0 + (g1 - g0) * t;
		size_t k;

		for (k = 0; k < ch; k++) {
			size_t idx = j * ch + k;
			dst[idx] = src[idx] * gain;
		}
	}

	st->conceal_frames += frames;

	return frames * ch;
}


/**
 * JACK process callback — called once per period in the RT thread.
 * NOTE: no memory allocation here.
 */
static int process_handler(jack_nframes_t nframes, void *arg)
{
	struct auplay_st *st = arg;
	struct auframe af;
	size_t sampc = nframes * st->prm.ch;  /* JACK-rate samples this period */
	size_t ch, j;

	if (st->prm.fmt == AUFMT_S16LE ||
	    (st->prm.fmt == AUFMT_FLOAT && st->resamp)) {
		/*
		 * Both S16LE and FLOAT-with-resampling need to request app
		 * audio at exactly the rate the resampler needs it, then
		 * land engine-rate samples into a carry buffer so that any
		 * excess from the resampler survives to the next callback.
		 */

		if (st->resamp) {
			int err;
			size_t sampc_rs = 0;

			/*
			 * Use auresamp_get_input_frames() (calls
			 * swr_get_delay() internally) so we request exactly
			 * the number of app-rate frames needed -- no more,
			 * no less -- accounting for carry-over already
			 * sitting in the engine-rate buffer.
			 */
			size_t carry_frames = st->extra / st->prm.ch;
			size_t need_out_frames = (nframes > carry_frames)
				? nframes - carry_frames : 0;

			/*
			 * Bias the request st->headroom_frames output
			 * frames high. On the fractional 147:160 ratio,
			 * ceil-rounding inside auresamp_get_input_frames()
			 * can still land short of need_out_frames once
			 * swr_convert() actually runs; requesting headroom
			 * pushes the resampler to (near-)always meet or
			 * exceed sampc, so the surplus rides st->extra into
			 * the next callback instead of tripping the
			 * zero-pad fallback below. headroom_frames starts
			 * at 1 and self-tunes upward (see the zero-pad
			 * branches below) whenever that fallback actually
			 * fires, so it converges to whatever this
			 * ratio/period size really needs rather than a
			 * fixed guess -- capped at
			 * JACK_PLAY_MAX_HEADROOM_FRAMES, which bounds
			 * sampv_rs_size/sampv_float_size in start_jack().
			 */
			size_t headroom = re_atomic_rlx(&st->headroom_frames);
			size_t input_frames = auresamp_get_input_frames(
				st->resamp,
				need_out_frames ?
					need_out_frames + headroom : 0);
			sampc_rs = input_frames * st->prm.ch;

			if (st->prm.fmt == AUFMT_S16LE) {
				bool hard_error = false;
				bool zero_filled = false;
				size_t avail = 0;
				size_t total;
				size_t carry;

				if (sampc_rs > st->sampv_rs_size)
					sampc_rs = st->sampv_rs_size;

				if (sampc_rs > 0) {
					auframe_init(&af, st->prm.fmt,
						     st->sampv_rs, sampc_rs,
						     st->prm.srate, st->prm.ch);
					st->wh(&af, st->arg);
				}

				if (sampc_rs > 0) {
					avail = st->sampv_lin_size - st->extra;
					err = auresamp(st->resamp,
						       st->sampv_lin + st->extra,
						       &avail,
						       st->sampv_rs, sampc_rs);
					if (err) {
						re_atomic_rlx_add(err == ENOMEM ?
							&st->enomem_count :
							&st->resamp_err_count, 1);
						avail = 0;
						hard_error = true;
					}
					else {
						avail -= avail % st->prm.ch;
					}
				}

				total = st->extra + avail;

				if (hard_error && total < sampc) {
					/* Genuine resampler failure: repeat +
					 * fade the last known-good period. */
					size_t gap = sampc - total;
					size_t filled = conceal_fill_s16(st,
						st->sampv_lin + total, gap);

					if (filled < gap)
						memset(st->sampv_lin + total + filled,
						       0, (gap - filled) *
						       sizeof(int16_t));

					re_atomic_rlx_add(&st->concealed_count, 1);
					total = sampc;
				}
				else if (total < sampc) {
					/* Benign shortfall -- the request
					 * headroom above should make this
					 * rare/cold-start-only, but if
					 * headroom_frames hasn't converged
					 * yet (or the ratio needs more), zero
					 * pad the small gap and self-tune: bump
					 * headroom_frames so future callbacks
					 * request more input. Not an error;
					 * must not disturb the concealment
					 * fade state, and must not be mistaken
					 * for a real period when seeding
					 * last_good_buf below. */
					memset(st->sampv_lin + total, 0,
					       (sampc - total) *
					       sizeof(int16_t));
					total = sampc;
					zero_filled = true;

					re_atomic_rlx_add(&st->zero_fill_count, 1);
					{
						size_t hf = re_atomic_rlx(
							&st->headroom_frames);
						if (hf < JACK_PLAY_MAX_HEADROOM_FRAMES)
							re_atomic_rlx_set(
								&st->headroom_frames,
								hf + 1);
					}
				}

				if (!hard_error && !zero_filled) {
					memcpy(st->last_good_buf, st->sampv_lin,
					       sampc * sizeof(int16_t));
					st->last_good_sampc = sampc;
					st->conceal_frames = 0;
				}

				/* Convert exactly sampc samples to float for JACK */
				auconv_from_s16(AUFMT_FLOAT, st->sampv,
						st->sampv_lin, sampc);

				/* Save any excess for the next callback */
				carry = total - sampc;
				carry -= carry % st->prm.ch;
				if (carry > 0)
					memmove(st->sampv_lin,
						st->sampv_lin + sampc,
						carry * sizeof(int16_t));
				st->extra = carry;
			}
			else {
				/*
				 * AUFMT_FLOAT: resample float samples
				 * directly (no S16 round-trip).
				 */
				bool hard_error = false;
				bool zero_filled = false;
				size_t avail = 0;
				size_t total;
				size_t carry;

				if (sampc_rs > st->sampv_float_size)
					sampc_rs = st->sampv_float_size;

				if (sampc_rs > 0) {
					auframe_init(&af, st->prm.fmt,
						     st->sampv_float, sampc_rs,
						     st->prm.srate, st->prm.ch);
					st->wh(&af, st->arg);
				}

				if (sampc_rs > 0) {
					avail = st->sampv_lin_f_size - st->extra;
					err = auresampf(st->resamp,
							st->sampv_lin_f + st->extra,
							&avail,
							st->sampv_float, sampc_rs);
					if (err) {
						re_atomic_rlx_add(err == ENOMEM ?
							&st->enomem_count :
							&st->resamp_err_count, 1);
						avail = 0;
						hard_error = true;
					}
					else {
						avail -= avail % st->prm.ch;
					}
				}

				total = st->extra + avail;

				if (hard_error && total < sampc) {
					/* Genuine resampler failure: repeat +
					 * fade the last known-good period. */
					size_t gap = sampc - total;
					size_t filled = conceal_fill_float(st,
						st->sampv_lin_f + total, gap);

					if (filled < gap)
						memset(st->sampv_lin_f + total + filled,
						       0, (gap - filled) *
						       sizeof(float));

					re_atomic_rlx_add(&st->concealed_count, 1);
					total = sampc;
				}
				else if (total < sampc) {
					/* Benign shortfall -- the request
					 * headroom above should make this
					 * rare/cold-start-only, but if
					 * headroom_frames hasn't converged
					 * yet (or the ratio needs more), zero
					 * pad the small gap and self-tune: bump
					 * headroom_frames so future callbacks
					 * request more input. Not an error;
					 * must not disturb the concealment
					 * fade state, and must not be mistaken
					 * for a real period when seeding
					 * last_good_buf below. */
					memset(st->sampv_lin_f + total, 0,
					       (sampc - total) * sizeof(float));
					total = sampc;
					zero_filled = true;

					re_atomic_rlx_add(&st->zero_fill_count, 1);
					{
						size_t hf = re_atomic_rlx(
							&st->headroom_frames);
						if (hf < JACK_PLAY_MAX_HEADROOM_FRAMES)
							re_atomic_rlx_set(
								&st->headroom_frames,
								hf + 1);
					}
				}

				if (!hard_error && !zero_filled) {
					memcpy(st->last_good_buf, st->sampv_lin_f,
					       sampc * sizeof(float));
					st->last_good_sampc = sampc;
					st->conceal_frames = 0;
				}

				memcpy(st->sampv, st->sampv_lin_f,
				       sampc * sizeof(float));

				/* Save any excess for the next callback */
				carry = total - sampc;
				carry -= carry % st->prm.ch;
				if (carry > 0)
					memmove(st->sampv_lin_f,
						st->sampv_lin_f + sampc,
						carry * sizeof(float));
				st->extra = carry;
			}
		}
		else {
			/* S16LE at same rate — no resampling needed */
			auframe_init(&af, st->prm.fmt, st->sampv_lin, sampc,
				     st->prm.srate, st->prm.ch);
			st->wh(&af, st->arg);
			auconv_from_s16(AUFMT_FLOAT, st->sampv,
					st->sampv_lin, sampc);
		}
	}
	else {
		/* AUFMT_FLOAT, no resampling */
		auframe_init(&af, st->prm.fmt, st->sampv, sampc,
			     st->prm.srate, st->prm.ch);
		st->wh(&af, st->arg);
	}

	/* de-interleave floats [LRLRLRLR] -> [LLLLL]+[RRRRR] */
	for (ch = 0; ch < st->prm.ch; ch++) {

		jack_default_audio_sample_t *buffer;

		buffer = jack_port_get_buffer(st->portv[ch], nframes);

		for (j = 0; j < nframes; j++) {
			float samp = st->sampv[j * st->prm.ch + ch];
			buffer[j] = samp * st->out_gain;
		}
	}

	re_atomic_rlx_add(&st->frames_delivered, 1);

	return 0;
}


/* Fix 5: report xruns so they are visible in logs */
static int xrun_handler(void *arg)
{
	(void)arg;
	warning("jack: player xrun — buffer underrun/overrun\n");
	return 0;
}


/* Main-thread only: periodic summary of RT-thread diagnostic counters */
static void report_handler(void *arg)
{
	struct auplay_st *st = arg;
	size_t resamp_err, enomem, concealed, zero_fill;

	resamp_err = re_atomic_rlx(&st->resamp_err_count);
	enomem     = re_atomic_rlx(&st->enomem_count);
	concealed  = re_atomic_rlx(&st->concealed_count);
	zero_fill  = re_atomic_rlx(&st->zero_fill_count);

	if (resamp_err != st->rep_resamp_err || enomem != st->rep_enomem ||
	    concealed != st->rep_concealed || zero_fill != st->rep_zero_fill) {

		info("jack: player resampler stats:"
		     " delivered=%zu concealed=%zu enomem=%zu err=%zu"
		     " zero_fill=%zu headroom=%zu\n",
		     re_atomic_rlx(&st->frames_delivered),
		     concealed, enomem, resamp_err, zero_fill,
		     re_atomic_rlx(&st->headroom_frames));

		st->rep_resamp_err = resamp_err;
		st->rep_enomem     = enomem;
		st->rep_concealed  = concealed;
		st->rep_zero_fill  = zero_fill;
	}

	tmr_start(&st->tmr, 1000, report_handler, st);
}


static void auplay_destructor(void *arg)
{
	struct auplay_st *st = arg;

	info("jack: player destroy\n");

	tmr_cancel(&st->tmr);

	if (st->client)
		jack_client_close(st->client);

	mem_deref(st->sampv);
	mem_deref(st->sampv_float);
	mem_deref(st->portv);
	mem_deref(st->resamp);
	mem_deref(st->sampv_rs);
	mem_deref(st->sampv_lin);
	mem_deref(st->sampv_lin_f);
	mem_deref(st->last_good_buf);
}


static int start_jack(struct auplay_st *st)
{
	struct conf *conf = conf_cur();
	const char **ports;
	const char *client_name = "baresip";
	char server_name[32] = "default";
	char *conf_name;
	jack_options_t options = JackServerName;
	jack_status_t status;
	unsigned ch;
	size_t len;
	size_t period_in_frames = 0;

	bool jack_connect_ports = true;
	(void)conf_get_bool(conf, "jack_connect_ports", &jack_connect_ports);

	/* output gain: default 1.0 (unity), negative values clamped to 0 */
	{
		double out_gain_d = 1.0;
		(void)conf_get_float(conf, "jack_out_gain", &out_gain_d);
		if (out_gain_d < 0.0)
			out_gain_d = 0.0;
		st->out_gain = (float)out_gain_d;
	}

	info("jack: playback output gain: %.2f\n", (double)st->out_gain);

	/* open a client connection to the JACK server */
	len = jack_client_name_size();
	conf_name = mem_alloc(len + 1, NULL);

	conf_get_str(conf, "jack_server_name", server_name,
		     sizeof(server_name));

	if (!conf_get_str(conf, "jack_client_name", conf_name, len)) {
		st->client = jack_client_open(conf_name, options,
					      &status, server_name);
	}
	else {
		st->client = jack_client_open(client_name, options,
					      &status, server_name);
	}
	mem_deref(conf_name);

	if (!st->client) {
		warning("jack: jack_client_open() failed, "
			"status = 0x%2.0x\n", status);
		if (status & JackServerFailed)
			warning("jack: Unable to connect to JACK server\n");
		return ENODEV;
	}
	if (status & JackServerStarted)
		info("jack: JACK server started\n");

	client_name = jack_get_client_name(st->client);
	info("jack: player unique name `%s' assigned\n", client_name);

	jack_set_process_callback(st->client, process_handler, st);
	jack_set_xrun_callback(st->client, xrun_handler, st);  /* fix 5 */

	/* Cache engine parameters — read once here, never in the RT callback */
	st->engine_srate = jack_get_sample_rate(st->client);
	st->nframes      = jack_get_buffer_size(st->client);

	/* jack_get_sample_rate() can occasionally return a bogus value
	 * (observed as 0 or UINT32_MAX) immediately after jack_client_open(),
	 * most likely due to a race where the client connects while the
	 * JACK server is still finishing engine bring-up (e.g. autostart)
	 * or another client is mid-connect. Retry briefly before giving up
	 * rather than feeding a garbage rate into the resampler setup below,
	 * which would otherwise fail deep inside libswresample with a
	 * confusing "out of range" error.
	 */
	if (st->engine_srate == 0 || st->engine_srate == (jack_nframes_t)-1) {
		int retry;

		warning("jack: engine sample rate looks invalid (%" PRIu32
			"), retrying...\n", st->engine_srate);

		for (retry = 1; retry <= 5; retry++) {
			sys_msleep(20);
			st->engine_srate = jack_get_sample_rate(st->client);

			info("jack: retry %d/5: engine sample rate now"
			     " %" PRIu32 "\n", retry, st->engine_srate);

			if (st->engine_srate != 0 &&
			    st->engine_srate != (jack_nframes_t)-1)
				break;
		}

		if (st->engine_srate == 0 ||
		    st->engine_srate == (jack_nframes_t)-1) {
			warning("jack: engine sample rate still invalid"
				" (%" PRIu32 ") after retrying, "
				"aborting player start\n", st->engine_srate);
			return EAGAIN;
		}

		info("jack: engine sample rate recovered to %" PRIu32
		     " after %d retr%s\n", st->engine_srate, retry,
		     retry == 1 ? "y" : "ies");
	}

	info("jack: engine sample rate: %" PRIu32 " max_frames=%u\n",
	     st->engine_srate, st->nframes);

	/* Maximum app-rate input frames the resampler will ever be asked
	 * for in one period -- bounds the external resampler's reservoir
	 * (see auresamp_setup()) and sizes sampv_rs/sampv_float below.
	 * Includes headroom for the self-tuning request bias in
	 * process_handler() (see st->headroom_frames) so that even at
	 * JACK_PLAY_MAX_HEADROOM_FRAMES of engine-rate headroom, the
	 * resulting app-rate request can never exceed sampv_rs_size /
	 * sampv_float_size and get silently truncated by the sampc_rs
	 * clamp -- that would defeat the self-tuning entirely and hide
	 * the problem instead of fixing it. */
	period_in_frames = ((size_t)st->nframes * st->prm.srate +
			     st->engine_srate - 1) / st->engine_srate;
	period_in_frames += 4;
	period_in_frames += ((size_t)JACK_PLAY_MAX_HEADROOM_FRAMES *
			      st->prm.srate + st->engine_srate - 1) /
			     st->engine_srate;

	if (st->engine_srate != st->prm.srate) {
		if (st->prm.fmt == AUFMT_S16LE || st->prm.fmt == AUFMT_FLOAT) {
			int err;

			info("jack: enable resampler:"
			     " %uHz/%uch --> %uHz/%uch\n",
			     st->prm.srate, st->prm.ch,
			     st->engine_srate, st->prm.ch);

			st->resamp = mem_alloc(sizeof(*st->resamp), NULL);
			if (!st->resamp)
				return ENOMEM;

			auresamp_init(st->resamp);
			err = auresamp_setup(st->resamp,
					     st->prm.srate, st->prm.ch,
					     st->engine_srate, st->prm.ch,
					     period_in_frames,
					     st->prm.fmt == AUFMT_FLOAT);
			if (err) {
				warning("jack: could not setup resampler (%m)\n",
					err);
				return EINVAL;
			}

			st->extra = 0;
			re_atomic_rlx_set(&st->headroom_frames, 1);
		}
		else {
			warning("jack: samplerate %uHz expected\n",
				st->engine_srate);
			return EINVAL;
		}
	}

	if (st->prm.fmt == AUFMT_S16LE) {
		/*
		 * sampv_lin: S16 buffer at JACK engine rate.
		 * Sized for nframes + 5 % + 8-sample margin to absorb
		 * carry-over (at most 1-2 samples in practice).
		 */
		size_t out_sampc_cap = st->nframes * st->prm.ch;
		out_sampc_cap += (out_sampc_cap / 20) + (st->prm.ch * 8);

		st->sampv_lin_size = out_sampc_cap;
		st->sampv_lin = mem_zalloc(out_sampc_cap * sizeof(int16_t),
					   NULL);
		if (!st->sampv_lin)
			return ENOMEM;

		info("jack: player sampv_lin: %zu samples "
		     "(nframes=%u, ch=%u)\n",
		     st->sampv_lin_size, st->nframes, st->prm.ch);

		if (st->resamp) {
			/*
			 * sampv_rs: S16 buffer at app rate. period_in_frames
			 * already covers the maximum that
			 * auresamp_get_input_frames() can ever return for
			 * this nframes value.
			 */
			st->sampv_rs_size = period_in_frames * st->prm.ch;
			st->sampv_rs = mem_alloc(
				st->sampv_rs_size * sizeof(int16_t), NULL);
			if (!st->sampv_rs)
				return ENOMEM;

			info("jack: player sampv_rs: %zu samples "
			     "(%zu frames * %u ch)\n",
			     st->sampv_rs_size, period_in_frames, st->prm.ch);
		}
	}
	else if (st->prm.fmt == AUFMT_FLOAT && st->resamp) {
		/*
		 * sampv_lin_f: float carry buffer at JACK engine rate
		 * (Defect 5: resample float samples directly, no S16
		 * round-trip).
		 */
		size_t out_sampc_cap = st->nframes * st->prm.ch;
		out_sampc_cap += (out_sampc_cap / 20) + (st->prm.ch * 8);

		st->sampv_lin_f_size = out_sampc_cap;
		st->sampv_lin_f = mem_zalloc(out_sampc_cap * sizeof(float),
					     NULL);
		if (!st->sampv_lin_f)
			return ENOMEM;

		info("jack: player sampv_lin_f: %zu samples "
		     "(nframes=%u, ch=%u)\n",
		     st->sampv_lin_f_size, st->nframes, st->prm.ch);

		/* sampv_float: float buffer at app rate (resampler input) */
		st->sampv_float_size = period_in_frames * st->prm.ch;
		st->sampv_float = mem_alloc(
			st->sampv_float_size * sizeof(float), NULL);
		if (!st->sampv_float)
			return ENOMEM;

		info("jack: player sampv_float: %zu samples "
		     "(%zu frames * %u ch)\n",
		     st->sampv_float_size, period_in_frames, st->prm.ch);
	}

	if (st->resamp) {
		/* Concealment buffer: one engine-rate period, same element
		 * type as the active carry buffer, zero-initialized so an
		 * error before the first successful conversion yields
		 * silence rather than garbage. */
		size_t sampc = (size_t)st->nframes * st->prm.ch;
		size_t elem_size = (st->prm.fmt == AUFMT_S16LE) ?
			sizeof(int16_t) : sizeof(float);

		st->last_good_buf = mem_zalloc(sampc * elem_size, NULL);
		if (!st->last_good_buf)
			return ENOMEM;
		st->last_good_sampc = sampc;

		st->fade_len_frames = (size_t)st->engine_srate * 5 / 1000;
		if (!st->fade_len_frames)
			st->fade_len_frames = 1;
	}

	st->sampc = st->nframes * st->prm.ch;
	st->sampv = mem_alloc(st->sampc * sizeof(float), NULL);
	if (!st->sampv)
		return ENOMEM;

	/* create one output port per channel */
	for (ch = 0; ch < st->prm.ch; ch++) {

		char buf[32];
		re_snprintf(buf, sizeof(buf), "output_%u", ch + 1);

		st->portv[ch] = jack_port_register(st->client, buf,
						   JACK_DEFAULT_AUDIO_TYPE,
						   JackPortIsOutput, 0);
		if (!st->portv[ch]) {
			warning("jack: no more JACK ports available\n");
			return ENODEV;
		}
	}

	if (jack_activate(st->client)) {
		warning("jack: cannot activate client");
		return ENODEV;
	}

	tmr_init(&st->tmr);
	tmr_start(&st->tmr, 1000, report_handler, st);

	if (jack_connect_ports) {

		unsigned i;

		if (st->device) {
			info("jack: connect input ports matching regexp %s\n",
			     st->device);
			ports = jack_get_ports(st->client, st->device, NULL,
					       JackPortIsInput);
		}
		else {
			info("jack: connect physical input ports\n");
			ports = jack_get_ports(st->client, NULL, NULL,
					       JackPortIsInput |
					       JackPortIsPhysical);
		}

		if (!ports) {
			warning("jack: no input ports found\n");
			return ENODEV;
		}

		ch = 0;
		for (i = 0; ports[i] != NULL; i++) {
			if (jack_connect(st->client,
					 jack_port_name(st->portv[ch]),
					 ports[i]))
				warning("jack: cannot connect input ports\n");

			if (++ch >= st->prm.ch)
				ch = 0;
		}

		jack_free(ports);
	}

	return 0;
}


int jack_play_alloc(struct auplay_st **stp, const struct auplay *ap,
		    struct auplay_prm *prm, const char *device,
		    auplay_write_h *wh, void *arg)
{
	struct auplay_st *st;
	int err = 0;

	if (!stp || !ap || !prm || !wh)
		return EINVAL;

	info("jack: play %uHz,%uch\n", prm->srate, prm->ch);

	if (prm->fmt != AUFMT_FLOAT) {
		if (prm->fmt == AUFMT_S16LE) {
			info("jack: NOTE: source sample conversion"
			     " needed: %s --> %s\n",
			     aufmt_name(prm->fmt), aufmt_name(AUFMT_FLOAT));
		}
		else {
			warning("jack: playback: unsupported "
				"sample format (%s)\n",
				aufmt_name(prm->fmt));
			return ENOTSUP;
		}
	}

	st = mem_zalloc(sizeof(*st), auplay_destructor);
	if (!st)
		return ENOMEM;

	st->prm = *prm;
	st->wh  = wh;
	st->arg = arg;

	if (str_isset(device))
		st->device = device;

	st->portv = mem_reallocarray(NULL, prm->ch, sizeof(*st->portv), NULL);
	if (!st->portv) {
		err = ENOMEM;
		goto out;
	}

	err = start_jack(st);
	if (err)
		goto out;

	info("jack: sampc=%zu\n", st->sampc);

 out:
	if (err)
		mem_deref(st);
	else
		*stp = st;

	return err;
}
