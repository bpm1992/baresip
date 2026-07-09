/**
 * @file jack_src.c  JACK audio driver -- source
 *
 * Copyright (C) 2010 Alfred E. Heggestad
 */
#include <string.h>
#include <re.h>
#include <rem.h>
#include <baresip.h>
#include <math.h>
#include <jack/jack.h>
#include "mod_jack.h"


struct ausrc_st {
	struct ausrc_prm prm;
	float *sampv;
	size_t sampc;             /* includes number of channels */
	ausrc_read_h *rh;
	void *arg;
	const char *device;

	jack_client_t *client;
	jack_port_t **portv;
	jack_nframes_t nframes;       /* num frames per port (channel) */
	float in_gain;                /* input gain (0.0 - 1.0+) */

	struct auresamp *resamp;
	int16_t *sampv_lin;
	int16_t *sampv_rs;
	size_t sampv_rs_size;     /* allocated size of sampv_rs buffer (in samples) */

	/* Concealment on resampler error (never drop a JACK period) */
	void *last_good_buf;      /* same type/size as the delivered buffer */
	size_t last_good_sampc;
	size_t conceal_frames;    /* consecutive concealed frames since last success */
	size_t fade_len_frames;   /* ~5ms fade-to-silence window */

	/* Diagnostics -- updated on the RT thread, read on the main thread */
	RE_ATOMIC size_t resamp_err_count;
	RE_ATOMIC size_t enomem_count;
	RE_ATOMIC size_t concealed_count;
	RE_ATOMIC size_t frames_delivered;

	struct tmr tmr;               /* main-thread stats reporting */
	size_t rep_resamp_err;
	size_t rep_enomem;
	size_t rep_concealed;
};


/**
 * Compute the [gain_start, gain_end) of a linear fade-to-silence ramp for
 * the next `frames` samples of concealment, based on how many frames have
 * already been concealed back-to-back.
 */
static void conceal_gain_range(struct ausrc_st *st, size_t frames,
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


/* Repeat (and fade, on sustained errors) the last good S16 frame */
static size_t conceal_s16(struct ausrc_st *st, int16_t *dst, size_t sampc_max)
{
	const int16_t *src = st->last_good_buf;
	size_t ch = st->prm.ch;
	size_t sampc = st->last_good_sampc;
	size_t frames, j;
	float g0, g1;

	if (sampc > sampc_max)
		sampc = sampc_max;

	frames = sampc / ch;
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


/* Repeat (and fade, on sustained errors) the last good float frame */
static size_t conceal_float(struct ausrc_st *st, float *dst, size_t sampc_max)
{
	const float *src = st->last_good_buf;
	size_t ch = st->prm.ch;
	size_t sampc = st->last_good_sampc;
	size_t frames, j;
	float g0, g1;

	if (sampc > sampc_max)
		sampc = sampc_max;

	frames = sampc / ch;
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


static int process_handler(jack_nframes_t nframes, void *arg)
{
	struct ausrc_st *st = arg;
	struct auframe af;
	size_t sampc = nframes * st->prm.ch;
	size_t ch, j;
	uint64_t ts;
	int err;

	ts = jack_frames_to_time(st->client, jack_last_frame_time(st->client));

	/* 3. de-interleave [LRLRLRLR] -> [LLLLL]+[RRRRR] */
	for (ch = 0; ch < st->prm.ch; ch++) {

		const jack_default_audio_sample_t *buffer;

		buffer = jack_port_get_buffer(st->portv[ch], st->nframes);

		for (j = 0; j < nframes; j++) {
			float samp = buffer[j] * st->in_gain;
			st->sampv[j*st->prm.ch + ch] = samp;
		}
	}

	if (st->prm.fmt == AUFMT_S16LE) {
		/* convert from float to 16-bit */
		auconv_to_s16(st->sampv_lin, AUFMT_FLOAT, st->sampv, sampc);

		if (st->resamp) {
			size_t out_sampc_max = st->sampv_rs_size; /* in samples (incl. channels) */
			size_t out_sampc = out_sampc_max;

			/* resample from JACK engine rate to application rate */
			err = auresamp(st->resamp,
						   st->sampv_rs, &out_sampc,
						   st->sampv_lin, sampc);

			if (err) {
				re_atomic_rlx_add(err == ENOMEM ?
					&st->enomem_count : &st->resamp_err_count, 1);

				out_sampc = conceal_s16(st, st->sampv_rs, out_sampc_max);
			}
			else {
				if (out_sampc > out_sampc_max)
					out_sampc = out_sampc_max;
				/* ensure multiple of channels */
				out_sampc -= (out_sampc % st->prm.ch);

				memcpy(st->last_good_buf, st->sampv_rs,
				       out_sampc * sizeof(int16_t));
				st->last_good_sampc = out_sampc;
				st->conceal_frames = 0;
			}

			auframe_init(&af, st->prm.fmt, st->sampv_rs, out_sampc,
						 st->prm.srate, st->prm.ch);
		}
		else {
			/* same sample rate, no resampling needed */
			auframe_init(&af, st->prm.fmt, st->sampv_lin, sampc,
				     st->prm.srate, st->prm.ch);
		}
	}
	else if (st->prm.fmt == AUFMT_FLOAT && st->resamp) {
		/* AUFMT_FLOAT with resampling -- resample float samples
		 * directly, no S16 round-trip */
		size_t out_sampc_max = st->sampv_rs_size;
		size_t out_sampc = out_sampc_max;

		/* resample from JACK engine rate to application rate */
		err = auresampf(st->resamp,
					   st->sampv, &out_sampc,
					   st->sampv, sampc);

		if (err) {
			re_atomic_rlx_add(err == ENOMEM ?
				&st->enomem_count : &st->resamp_err_count, 1);

			out_sampc = conceal_float(st, st->sampv, out_sampc_max);
		}
		else {
			if (out_sampc > out_sampc_max)
				out_sampc = out_sampc_max;
			/* ensure multiple of channels */
			out_sampc -= (out_sampc % st->prm.ch);

			memcpy(st->last_good_buf, st->sampv,
			       out_sampc * sizeof(float));
			st->last_good_sampc = out_sampc;
			st->conceal_frames = 0;
		}

		auframe_init(&af, st->prm.fmt, st->sampv, out_sampc,
					 st->prm.srate, st->prm.ch);
	}
	else {
		/* AUFMT_FLOAT - no resampling supported */
		auframe_init(&af, st->prm.fmt, st->sampv, sampc, st->prm.srate,
			     st->prm.ch);
	}

	af.timestamp = ts;

	/* 1. read data from app (signed 16-bit) interleaved */
	st->rh(&af, st->arg);
	re_atomic_rlx_add(&st->frames_delivered, 1);

	return 0;
}


/* Fix 5: report xruns so they are visible in logs */
static int xrun_handler(void *arg)
{
	(void)arg;
	warning("jack: source xrun — buffer underrun/overrun\n");
	return 0;
}


/* Main-thread only: periodic summary of RT-thread diagnostic counters */
static void report_handler(void *arg)
{
	struct ausrc_st *st = arg;
	size_t resamp_err, enomem, concealed;

	resamp_err = re_atomic_rlx(&st->resamp_err_count);
	enomem     = re_atomic_rlx(&st->enomem_count);
	concealed  = re_atomic_rlx(&st->concealed_count);

	if (resamp_err != st->rep_resamp_err || enomem != st->rep_enomem ||
	    concealed != st->rep_concealed) {

		info("jack: source resampler stats:"
		     " delivered=%zu concealed=%zu enomem=%zu err=%zu\n",
		     re_atomic_rlx(&st->frames_delivered),
		     concealed, enomem, resamp_err);

		st->rep_resamp_err = resamp_err;
		st->rep_enomem     = enomem;
		st->rep_concealed  = concealed;
	}

	tmr_start(&st->tmr, 1000, report_handler, st);
}


static void ausrc_destructor(void *arg)
{
	struct ausrc_st *st = arg;

	info("jack: source destroy\n");

	tmr_cancel(&st->tmr);

	if (st->client)
		jack_client_close(st->client);

	mem_deref(st->sampv);
	mem_deref(st->portv);
	mem_deref(st->resamp);
	mem_deref(st->sampv_rs);
	mem_deref(st->sampv_lin);
	mem_deref(st->last_good_buf);
}


static int start_jack(struct ausrc_st *st)
{
	struct conf *conf = conf_cur();
	const char **ports;
	const char *client_name = "baresip";
	char server_name[32] = "default";
	char *conf_name;
	jack_options_t options = JackServerName;
	jack_status_t status;
	unsigned ch;
	jack_nframes_t engine_srate;
	size_t len;

	bool jack_connect_ports = true;
	(void)conf_get_bool(conf, "jack_connect_ports",
				&jack_connect_ports);

	/* input gain: default 1.0 (unity), <1.0 attenuates */
	{
		double in_gain_d = 1.0;
		(void)conf_get_float(conf, "jack_in_gain", &in_gain_d);
		if (in_gain_d < 0.0)
			in_gain_d = 0.0;
		st->in_gain = (float)in_gain_d;
	}

	info("jack: source input gain: %.2f\n", (double)st->in_gain);

	/* open a client connection to the JACK server */
	len = jack_client_name_size();
	conf_name = mem_alloc(len+1, NULL);

	conf_get_str(conf, "jack_server_name", server_name,
		     sizeof(server_name));

	if (!conf_get_str(conf, "jack_client_name",
			conf_name, len)) {
		st->client = jack_client_open(conf_name, options,
						&status, server_name);
	}
	else {
		st->client = jack_client_open(client_name, options,
							&status, server_name);
	}
	mem_deref(conf_name);

	if (st->client == NULL) {
		warning("jack: jack_client_open() failed, "
			"status = 0x%2.0x\n", status);

		if (status & JackServerFailed) {
			warning("jack: Unable to connect to JACK server\n");
		}
		return ENODEV;
	}
	if (status & JackServerStarted) {
		info("jack: JACK server started\n");
	}
	client_name = jack_get_client_name(st->client);
	info("jack: destination unique name `%s' assigned\n", client_name);

	jack_set_process_callback(st->client, process_handler, st);
	jack_set_xrun_callback(st->client, xrun_handler, st);  /* fix 5 */

	engine_srate = jack_get_sample_rate(st->client);
	st->nframes  = jack_get_buffer_size(st->client);

	/* jack_get_sample_rate() can occasionally return a bogus value
	 * (observed as 0 or UINT32_MAX) immediately after jack_client_open(),
	 * most likely due to a race where the client connects while the
	 * JACK server is still finishing engine bring-up (e.g. autostart)
	 * or another client is mid-connect. Retry briefly before giving up
	 * rather than feeding a garbage rate into the resampler setup below,
	 * which would otherwise fail deep inside libswresample with a
	 * confusing "out of range" error.
	 */
	if (engine_srate == 0 || engine_srate == (jack_nframes_t)-1) {
		int retry;

		warning("jack: engine sample rate looks invalid (%" PRIu32
			"), retrying...\n", engine_srate);

		for (retry = 1; retry <= 5; retry++) {
			sys_msleep(20);
			engine_srate = jack_get_sample_rate(st->client);

			info("jack: retry %d/5: engine sample rate now"
			     " %" PRIu32 "\n", retry, engine_srate);

			if (engine_srate != 0 &&
			    engine_srate != (jack_nframes_t)-1)
				break;
		}

		if (engine_srate == 0 || engine_srate == (jack_nframes_t)-1) {
			warning("jack: engine sample rate still invalid"
				" (%" PRIu32 ") after retrying, "
				"aborting source start\n", engine_srate);
			return EAGAIN;
		}

		info("jack: engine sample rate recovered to %" PRIu32
		     " after %d retr%s\n", engine_srate, retry,
		     retry == 1 ? "y" : "ies");
	}

	info("jack: engine sample rate: %" PRIu32 " max_frames=%u\n",
	     engine_srate, st->nframes);

	/* currently the application must use the same sample-rate
	   as the jack server backend for floats;
	   for s16le we can do resampling and convert from floats */
	if (engine_srate != st->prm.srate) {
		if (st->prm.fmt == AUFMT_S16LE || st->prm.fmt == AUFMT_FLOAT) {
			int err;

			info("jack: enable resampler:"
					" %uHz/%uch --> %uHz/%uch\n",
	    			engine_srate, st->prm.ch,
					st->prm.srate, st->prm.ch);

			st->resamp = mem_alloc(sizeof(*st->resamp), NULL);
			if (!st->resamp)
				return ENOMEM;

			auresamp_init(st->resamp);
			err = auresamp_setup(st->resamp,
                                     engine_srate, st->prm.ch,
                                     st->prm.srate, st->prm.ch,
                                     st->nframes,
                                     st->prm.fmt == AUFMT_FLOAT);

			if (err) {
				warning("jack: could not setup resampler"
                        	        " (%m)\n", err);
				return EINVAL;
			}

		}
		else {
			warning("jack: samplerate %uHz expected\n", engine_srate);
			return EINVAL;
		}
	}

	if (st->prm.fmt == AUFMT_S16LE) {
		/* Scratch buffer for the float->s16 conversion (used both
		 * as the final S16LE output when no resampling is needed,
		 * and as the resampler input otherwise). */
		st->sampv_lin = mem_alloc(st->nframes *
			st->prm.ch * sizeof(int16_t), NULL);

		if (!st->sampv_lin)
			return ENOMEM;
	}

	if (st->resamp) {
		/* Compute precise worst-case output frames for this JACK period
		 * out_frames = ceil(nframes * target_srate / engine_srate)
		 * Add generous safety margin to account for filter latency.
		 */
		const uint32_t target_srate = st->prm.srate;
		const uint32_t eng_srate    = engine_srate; /* from above */
		size_t out_frames = (size_t)((st->nframes * (uint64_t)target_srate
									  + eng_srate - 1) / eng_srate);
		out_frames += 256; /* safety margin in frames */

		/* Total samples = frames * channels */
		st->sampv_rs_size = out_frames * st->prm.ch;

		if (st->prm.fmt == AUFMT_S16LE) {
			st->sampv_rs = mem_alloc(
				st->sampv_rs_size * sizeof(int16_t), NULL);
			if (!st->sampv_rs)
				return ENOMEM;
		}

		/* Concealment buffer: same element type as the
		 * delivered format, zero-initialized so an error
		 * before the first successful conversion yields
		 * silence rather than garbage. */
		st->last_good_buf = mem_zalloc(st->sampv_rs_size *
			(st->prm.fmt == AUFMT_S16LE ?
				sizeof(int16_t) : sizeof(float)), NULL);
		if (!st->last_good_buf)
			return ENOMEM;
		st->last_good_sampc = st->sampv_rs_size;

		st->fade_len_frames = (size_t)st->prm.srate * 5 / 1000;
		if (!st->fade_len_frames)
			st->fade_len_frames = 1;

		info("jack: source allocated resampling buffer: %zu samples "
			 "(%zu frames * %u ch, eng %u -> tgt %u)\n",
			 st->sampv_rs_size, out_frames, st->prm.ch,
			 eng_srate, target_srate);
	}

	st->sampc = st->nframes * st->prm.ch;
	{
		/* Allocate float buffer large enough for both JACK input period and
		   potential resampled output when format is FLOAT. */
		size_t sampv_float_cap = st->sampc;
		if (st->prm.fmt == AUFMT_FLOAT && st->resamp) {
			/* resampled output (in samples incl. channels) equals s16 rs size */
			if (st->sampv_rs_size > sampv_float_cap)
				sampv_float_cap = st->sampv_rs_size;
		}
		st->sampv = mem_alloc(sampv_float_cap * sizeof(float), NULL);
	}
	if (!st->sampv)
		return ENOMEM;

	/* create one port per channel */
	for (ch=0; ch<st->prm.ch; ch++) {

		char buf[32];
		re_snprintf(buf, sizeof(buf), "input_%u", ch+1);

		st->portv[ch] = jack_port_register(st->client, buf,
						   JACK_DEFAULT_AUDIO_TYPE,
						   JackPortIsInput, 0);
		if ( st->portv[ch] == NULL) {
			warning("jack: no more JACK ports available\n");
			return ENODEV;
		}
	}

	/* Tell the JACK server that we are ready to roll.  Our
	 * process() callback will start running now. */

	if (jack_activate (st->client)) {
		warning("jack: cannot activate client");
		return ENODEV;
	}

	tmr_init(&st->tmr);
	tmr_start(&st->tmr, 1000, report_handler, st);

	if (jack_connect_ports) {

		/* If device is specified, get the ports matching the
		 * regexp specified in the device string. Otherwise, get all
		 * physical ports. */
		if (st->device) {
			info("jack: connect output ports matching regexp %s\n",
				st->device);
			ports = jack_get_ports (st->client, st->device, NULL,
						JackPortIsOutput);
		}
		else {
			info("jack: connect to physical output ports\n");
			ports = jack_get_ports (st->client, NULL, NULL,
				JackPortIsOutput | JackPortIsPhysical);
		}

		if (ports == NULL) {
			warning("jack: no output ports found\n");
			return ENODEV;
		}

		{
			/* Connect all ports. In case of fewer physical ports than
			   requested channels, cycle across available ports. */
			unsigned i;
			ch = 0;
			for (i = 0; ports[i] != NULL; i++) {
				if (jack_connect(st->client, ports[i],
								 jack_port_name(st->portv[ch]))) {
					warning("jack: cannot connect output ports\n");
				}
				++ch;
				if (ch >= st->prm.ch)
					ch = 0;
			}
		}

		jack_free(ports);
	}

	return 0;
}


int jack_src_alloc(struct ausrc_st **stp, const struct ausrc *as,
		   struct ausrc_prm *prm, const char *device,
		   ausrc_read_h *rh, ausrc_error_h *errh, void *arg)
{
	struct ausrc_st *st;
	int err = 0;

	(void)errh;

	if (!stp || !as || !prm || !rh)
		return EINVAL;

	if (prm->fmt != AUFMT_FLOAT) {
		if (prm->fmt == AUFMT_S16LE) {
			info("jack: NOTE: source sample conversion"
				" needed: %s  -->  %s\n",
				aufmt_name(AUFMT_FLOAT), aufmt_name(prm->fmt));
		}
		else {
			warning("jack: source: unsupported sample format (%s)\n",
				aufmt_name(prm->fmt));
			return ENOTSUP;
		}
	}

	st = mem_zalloc(sizeof(*st), ausrc_destructor);
	if (!st)
		return ENOMEM;

	st->prm = *prm;
	st->rh  = rh;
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

	info("jack: source sampc=%zu\n", st->sampc);

 out:
	if (err)
		mem_deref(st);
	else
		*stp = st;

	return err;
}
