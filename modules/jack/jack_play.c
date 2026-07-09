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
	int16_t *sampv_lin;
	size_t sampv_lin_size;    /* allocated samples in sampv_lin */
	int16_t *sampv_rs;
	size_t sampv_rs_size;     /* allocated samples in sampv_rs */
	float *sampv_float;       /* app-rate float input (AUFMT_FLOAT path only) */
	size_t sampv_float_size;
	size_t extra;             /* carry-over: valid S16 samples at start of
	                             sampv_lin from the previous callback */
	float out_gain;
};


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
		 * Both S16LE and FLOAT-with-resampling share a common
		 * S16 intermediate buffer (sampv_lin).  The carry-over
		 * field (st->extra) tracks samples left over from the
		 * previous callback when the resampler produced more than
		 * exactly nframes output.
		 */

		if (st->resamp) {
			int err;
			size_t sampc_rs = 0;

			/*
			 * Fix 2: use auresamp_get_input_frames() which calls
			 * swr_get_delay() internally, so we request exactly the
			 * number of app-rate frames needed — no more, no less.
			 *
			 * Fix 1: the old static formula added "+1" here, which
			 * over-drained the playout buffer by ~105 samples/sec.
			 * That over-drain is gone because auresamp_get_input_frames
			 * accounts for samples already buffered inside libswresample.
			 *
			 * Fix 4: subtract carry_frames already sitting in sampv_lin
			 * so we only request what is still missing for this period.
			 */
			size_t carry_frames = st->extra / st->prm.ch;
			size_t need_out_frames = (nframes > carry_frames)
				? nframes - carry_frames : 0;

			size_t input_frames = auresamp_get_input_frames(
				st->resamp, need_out_frames);
			sampc_rs = input_frames * st->prm.ch;

			/* Clamp to pre-allocated buffer */
			if (sampc_rs > st->sampv_rs_size)
				sampc_rs = st->sampv_rs_size;

			if (sampc_rs > 0) {
				if (st->prm.fmt == AUFMT_S16LE) {
					auframe_init(&af, st->prm.fmt,
						     st->sampv_rs, sampc_rs,
						     st->prm.srate, st->prm.ch);
					st->wh(&af, st->arg);
				}
				else {
					/* AUFMT_FLOAT: read floats, then
					 * convert to S16 for the resampler */
					if (sampc_rs > st->sampv_float_size)
						sampc_rs = st->sampv_float_size;

					auframe_init(&af, st->prm.fmt,
						     st->sampv_float, sampc_rs,
						     st->prm.srate, st->prm.ch);
					st->wh(&af, st->arg);

					auconv_to_s16(st->sampv_rs, AUFMT_FLOAT,
						      st->sampv_float, sampc_rs);
				}
			}

			/*
			 * Fix 4: resample into sampv_lin AFTER any carry-over
			 * samples already sitting there from last callback.
			 */
			size_t avail = 0;
			if (sampc_rs > 0) {
				avail = st->sampv_lin_size - st->extra;
				err = auresamp(st->resamp,
					       st->sampv_lin + st->extra,
					       &avail,
					       st->sampv_rs, sampc_rs);
				if (err) {
					info("jack: auresamp err: %d\n", err);
					return 0;
				}
				/* keep sample count channel-aligned */
				avail -= avail % st->prm.ch;
			}

			/* Total valid S16 samples in sampv_lin[0..total-1] */
			size_t total = st->extra + avail;

			/*
			 * Fix 3: if the resampler produced fewer than sampc
			 * samples (filter warmup, phase rounding), zero-fill the
			 * gap so JACK never sees stale data from a prior callback.
			 */
			if (total < sampc) {
				memset(st->sampv_lin + total, 0,
				       (sampc - total) * sizeof(int16_t));
				total = sampc;
			}

			/* Convert exactly sampc samples to float for JACK */
			auconv_from_s16(AUFMT_FLOAT, st->sampv,
					st->sampv_lin, sampc);

			/*
			 * Fix 4: save any excess resampler output so the next
			 * callback can consume it before requesting new app data.
			 */
			size_t carry = total - sampc;
			carry -= carry % st->prm.ch;  /* keep channel-aligned */
			if (carry > 0)
				memmove(st->sampv_lin,
					st->sampv_lin + sampc,
					carry * sizeof(int16_t));
			st->extra = carry;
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

	return 0;
}


/* Fix 5: report xruns so they are visible in logs */
static int xrun_handler(void *arg)
{
	(void)arg;
	warning("jack: player xrun — buffer underrun/overrun\n");
	return 0;
}


static void auplay_destructor(void *arg)
{
	struct auplay_st *st = arg;

	info("jack: player destroy\n");

	if (st->client)
		jack_client_close(st->client);

	mem_deref(st->sampv);
	mem_deref(st->sampv_float);
	mem_deref(st->portv);
	mem_deref(st->resamp);
	mem_deref(st->sampv_rs);
	mem_deref(st->sampv_lin);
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
					     st->engine_srate, st->prm.ch);
			if (err) {
				warning("jack: could not setup resampler (%m)\n",
					err);
				return EINVAL;
			}

			st->extra = 0;
		}
		else {
			warning("jack: samplerate %uHz expected\n",
				st->engine_srate);
			return EINVAL;
		}
	}

	if (st->prm.fmt == AUFMT_S16LE ||
	    (st->prm.fmt == AUFMT_FLOAT && st->resamp)) {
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
			 * sampv_rs: S16 buffer at app rate.
			 * Add 4-frame margin so the static allocation always
			 * covers the maximum that auresamp_get_input_frames()
			 * can ever return for this nframes value.
			 */
			size_t input_frames =
				((size_t)st->nframes * st->prm.srate +
				 st->engine_srate - 1) / st->engine_srate;
			input_frames += 4;

			st->sampv_rs_size = input_frames * st->prm.ch;
			st->sampv_rs = mem_alloc(
				st->sampv_rs_size * sizeof(int16_t), NULL);
			if (!st->sampv_rs)
				return ENOMEM;

			info("jack: player sampv_rs: %zu samples "
			     "(%zu frames * %u ch)\n",
			     st->sampv_rs_size, input_frames, st->prm.ch);

			if (st->prm.fmt == AUFMT_FLOAT) {
				st->sampv_float_size = st->sampv_rs_size;
				st->sampv_float = mem_alloc(
					st->sampv_float_size * sizeof(float),
					NULL);
				if (!st->sampv_float)
					return ENOMEM;

				info("jack: player sampv_float: %zu samples\n",
				     st->sampv_float_size);
			}
		}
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
