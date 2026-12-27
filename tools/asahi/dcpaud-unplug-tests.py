#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Unplug and replug a display while a DP audio stream plays.

The stream's sink goes and comes back while the program keeps its PCM open, as
PipeWire does. Whatever the order, the program must be able to prepare and
start the stream again (ALSA refuses that after DISCONNECTED), the stream must
play into the void while no sink is there, and it must reach the sink that is
connected next.

The fixture compiles the hotplug, prepare, trigger and sync_stop functions of
drivers/gpu/drm/apple/audio.c and the state checks of sound/core/pcm_native.c
against mocks of the DMA and firmware calls. The program is a model of
PipeWire's alsa_recover(): drop, prepare, start, errors ignored, once per
wakeup. --mutation names a change to the driver that the matrix must kill.
"""
import argparse
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
AUDIO = 'drivers/gpu/drm/apple/audio.c'
PCM = 'sound/core/pcm_native.c'

MUTATIONS = {
    # End the stream as if its card were gone.
    'disconnected': ('snd_pcm_stop(substream, SNDRV_PCM_STATE_XRUN);\n\t\tsnd_pcm_stream_unlock(substream);',
                     'snd_pcm_stop(substream, SNDRV_PCM_STATE_DISCONNECTED);\n'
                     '\t\tsnd_pcm_stream_unlock(substream);'),
    # Leave a stream that plays into the void there when a sink comes back.
    'no-return': ('\t\tif (connected && dcpaud_connection_up(cpriv))\n\t\t\treturn;\n',
                  '\t\tif (connected)\n\t\t\treturn;\n'),
    # End a stream that the program already moved to the new sink.
    'stop-current': ('\t\tif (connected && dcpaud_connection_up(cpriv))\n\t\t\treturn;\n', ''),
    # Fail the prepare while no sink is there.
    'prepare-fails': ('\t\tif (cpriv->open_unplugged || !dcpaud->connected ||\n',
                      '\t\tif (!dcpaud->connected)\n\t\t\treturn -ENXIO;\n'
                      '\t\tif (cpriv->open_unplugged || !dcpaud->connected ||\n'),
    # Fail the prepare for ever on a sink that does not take the format.
    'format-fails': ('\t\t\t\tcpriv->open_unplugged = true;\n\t\t\treturn 0;\n',
                     '\t\t\t\tcpriv->open_unplugged = true;\n\t\t\treturn -EINVAL;\n'),
    # Give up on the format for the sink that came while the old one was asked.
    'format-of-old-sink': ('\t\t\tif (dcpaud->connected && dcpaud->connection_cookie == cookie)\n', ''),
    # Start the DMA of a stream configured without a sink on an unconfigured channel.
    'no-dma-config': ('ret = dmaengine_slave_config(dcpaud->chan, &slave_config);\n\t\t\tif (ret)\n\t\t\t\treturn ret;\n\t\t}',
                      'ret = slave_config.direction < 0;\n\t\t}'),
    # End the link held for the new sink with a stream that played into the void.
    'drop-held-link': (' ||\n\t    (!READ_ONCE(dcpaud->stream_dma) && !READ_ONCE(dcpaud->dma_cleared) &&\n'
                       '\t     !dcpaud_no_sink(cpriv) && !dcpaud_connection_up(cpriv)))', ')'),
    # Leave a link that the stream prepared itself when its sink goes.
    'keep-own-link': ('\t     !dcpaud_no_sink(cpriv) && !dcpaud_connection_up(cpriv)))',
                      '\t     !dcpaud_connection_up(cpriv)))'),
    # Play into the void with a sink there that came during the prepare.
    'void-with-sink': ('\treturn cpriv->open_unplugged || !cpriv->dcpaud->connected;\n',
                       '\treturn cpriv->open_unplugged || !cpriv->dcpaud->connected ||\n'
                       '\t       cpriv->open_cookie != cpriv->dcpaud->connection_cookie;\n'),
    # Stop a link and DMA that a refused START never started.
    'stop-unstarted': ('\t\tif (!cpriv->pm_held)\n\t\t\treturn 0;\n', ''),
}


def block(text, start):
    opening = text.index('{', start)
    depth = 0
    for end in range(opening, len(text)):
        depth += text[end] == '{'
        depth -= text[end] == '}'
        if not depth:
            return text[start:end + 1] + '\n'
    raise AssertionError('unbalanced production block')


def function(text, name):
    match = re.search(r'\n(static [^\n;]*\b' + name + r'\([^;{}]*\)\n)\{', text)
    assert match, name
    return block(text, match.start(1))


HARNESS = r'''
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define IS_ENABLED(x) 1
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define WARN_ON(x) ((void)(x))
#define fallthrough __attribute__((__fallthrough__))
#define dev_dbg(d, ...) ((void)(d))
#define __free(x)
#define guard(kind) guard_##kind
#define guard_mutex(m) ((void)(m))
#define scoped_guard(kind, m) for (int __once = ((void)(m), 1); __once; __once = 0)
#define mutex_lock(m) ((void)(m))
#define mutex_unlock(m) ((void)(m))
#define snd_pcm_stream_lock(s) ((void)(s))
#define snd_pcm_stream_unlock(s) ((void)(s))
#define snd_pcm_stream_lock_irq(s) ((void)(s))
#define snd_pcm_stream_unlock_irq(s) ((void)(s))
#define cancel_delayed_work_sync(w) ((void)(w))
#define pm_runtime_get_sync(d) ((void)(d), ++pm)
#define pm_runtime_mark_last_busy(d) ((void)(d))
#define pm_runtime_put_autosuspend(d) ((void)(d), --pm)
#define __pm_runtime_put_autosuspend(d) ((void)(d), --pm)
#define EBADFD 77
#define DCPAUD_ELD_SIZE 4
#define DMA_MEM_TO_DEV 1
#define DMA_SLAVE_BUSWIDTH_4_BYTES 4
#define SND_JACK_AVOUT 1
#define SNDRV_CTL_EVENT_MASK_VALUE 1
#define SNDRV_PCM_STREAM_PLAYBACK 0
enum { SNDRV_PCM_HW_PARAM_FORMAT, SNDRV_PCM_HW_PARAM_CHANNELS, SNDRV_PCM_HW_PARAM_RATE };
enum { SNDRV_PCM_TRIGGER_STOP, SNDRV_PCM_TRIGGER_START, SNDRV_PCM_TRIGGER_SUSPEND,
       SNDRV_PCM_TRIGGER_RESUME };
typedef enum {
	SNDRV_PCM_STATE_OPEN, SNDRV_PCM_STATE_SETUP, SNDRV_PCM_STATE_PREPARED,
	SNDRV_PCM_STATE_RUNNING, SNDRV_PCM_STATE_XRUN, SNDRV_PCM_STATE_DRAINING,
	SNDRV_PCM_STATE_PAUSED, SNDRV_PCM_STATE_SUSPENDED, SNDRV_PCM_STATE_DISCONNECTED,
} snd_pcm_state_t;
typedef uint8_t u8;
typedef uint64_t u64;
typedef long long ktime_t;
static ktime_t ktime_get(void) { return 0; }

struct mutex { int unused; };
struct device { int unused; };
struct dma_chan { int unused; };
struct dma_slave_config { int direction, dst_addr_width; };
struct dcp_sound_cookie { int unused; };
struct snd_jack { int status; };
struct snd_kcontrol { int id; };
struct snd_card { void *private_data; };
struct snd_pcm { void *private_data; struct snd_card *card; };
struct snd_pcm_substream;
struct snd_pcm_runtime {
	snd_pcm_state_t state;
	struct snd_pcm_substream *trigger_master;
	bool stop_operating;
	int format, sleep, tsleep;
	unsigned int channels, rate;
	void *private_data;
	unsigned char *dma_area;
	size_t dma_bytes;
};
struct snd_pcm_ops {
	int (*prepare)(struct snd_pcm_substream *s);
	int (*trigger)(struct snd_pcm_substream *s, int cmd);
	int (*sync_stop)(struct snd_pcm_substream *s);
};
struct snd_pcm_substream {
	struct snd_pcm *pcm;
	struct snd_pcm_runtime *runtime;
	const struct snd_pcm_ops *ops;
	int stream, f_flags;
};
struct snd_interval { unsigned int min, max; };
struct snd_pcm_hw_params { int format; struct snd_interval i[3]; };
#define hw_param_mask(p, n) (&(p)->format)
#define snd_mask_set_format(m, f) (*(m) = (f))
#define hw_param_interval(p, n) (&(p)->i[n])

struct dcp_audio {
	struct device *dev, *dcp_dev;
	struct snd_card *card;
	struct dma_chan *chan;
	struct mutex data_lock, link_lock;
	bool connected, native_link;
	unsigned int connection_cookie;
	u8 eld[DCPAUD_ELD_SIZE];
	ktime_t connected_at;
	bool link_prepared, link_started, stream_dma, dma_cleared, silence_running;
};
struct dcpaud_card {
	struct dcp_audio *dcpaud;
	struct snd_jack *jack;
	struct snd_kcontrol *eld_ctl;
	struct snd_pcm_substream *substream;
	struct mutex runtime_lock;
	bool runtime_live, open_unplugged, void_running, pm_held;
	unsigned int open_cookie;
	struct dcp_sound_cookie selected_cookie;
	int void_work;
	u64 start_gen;
};

/* What the hardware does: DMA configured and running, for which connection */
static int pm;
static bool dma_on, dma_configured, sink_refuses, refuse_once;
static unsigned int sound_on;	/* connection_cookie of the sink that is played to */
static unsigned int bad_dma;	/* DMA started on a channel nobody configured */
static struct dcp_audio audio;

static struct snd_card *dcpaud_card_get(struct dcp_audio *d) { return d->card; }
static void snd_ctl_notify(struct snd_card *c, int mask, int *id) { }
static void snd_jack_report(struct snd_jack *j, int status) { j->status = status; }
static void wake_up(int *w) { }
static bool dcpaud_native_link(struct dcp_audio *d) { return d->native_link; }
/* The display goes or changes while the driver asks it, or before ALSA is PREPARED. */
static void (*during_read)(void), (*during_prepare)(void);
static void run_once(void (**hook)(void))
{
	void (*f)(void) = *hook;

	*hook = NULL;
	if (f)
		f();
}
static int dcpaud_read_remote_info(struct dcp_audio *d)
{
	int ret = d->connected ? 0 : -ENODEV;

	run_once(&during_read);
	return ret;
}
static int dcp_audiosrv_open(struct device *d) { return audio.connected ? 0 : -ENODEV; }
static bool dcp_audiosrv_link_live(struct device *d) { return audio.connected; }
static int dcp_audiosrv_prepare(struct device *d, struct dcp_sound_cookie *c) { return 0; }
static bool dcpaud_link_on;
static int dcp_audiosrv_startlink(struct device *d, struct dcp_sound_cookie *c, u64 *gen)
{
	dcpaud_link_on = true;
	return 0;
}
static int stray_stops;	/* links stopped that nobody started */
static int dcp_audiosrv_stoplink(struct device *d) { stray_stops += !dcpaud_link_on; dcpaud_link_on = false; return 0; }
static int dcpaud_select_cookie(struct dcpaud_card *c, struct snd_pcm_hw_params *p)
{
	bool refuses = sink_refuses;

	if (refuse_once)
		sink_refuses = refuse_once = false;
	return !refuses;
}
static int dmaengine_slave_config(struct dma_chan *c, struct dma_slave_config *cfg)
{
	dma_configured = cfg->direction == DMA_MEM_TO_DEV && cfg->dst_addr_width == 4;
	return 0;
}
static int snd_dmaengine_pcm_trigger(struct snd_pcm_substream *s, int cmd)
{
	dma_on = cmd == SNDRV_PCM_TRIGGER_START;
	bad_dma += dma_on && !dma_configured;
	sound_on = dma_on ? audio.connection_cookie : 0;
	return 0;
}
static int snd_dmaengine_pcm_sync_stop(struct snd_pcm_substream *s) { dma_on = false; return 0; }
static void dmaengine_terminate_async(struct dma_chan *c) { dma_on = false; }
static int apple_sio_synchronize_bounded(struct dma_chan *c) { return 0; }
static void dmaengine_synchronize(struct dma_chan *c) { }
static void dcpaud_link_teardown(struct dcp_audio *d)
{
	if (d->silence_running)
		pm--;
	d->link_prepared = d->link_started = d->silence_running = false;
}
static void dcpaud_drop_stale(struct dcp_audio *d)
{
	if (!d->connected)
		dcpaud_link_teardown(d);
}
static int dcpaud_silence_start(struct dcp_audio *d) { d->silence_running = true; return 0; }
static int dcpaud_link_prepare(struct dcpaud_card *c, struct snd_pcm_substream *s)
{
	dma_configured = c->dcpaud->link_prepared = true;
	return 0;
}
static int dcpaud_void_start(struct snd_pcm_substream *s);
static int dcp_pcm_native_start(struct snd_pcm_substream *s, int cmd);

/* The driver calls into the PCM core as in the kernel */
static int snd_pcm_running(struct snd_pcm_substream *s)
{
	return s->runtime->state == SNDRV_PCM_STATE_RUNNING ||
	       s->runtime->state == SNDRV_PCM_STATE_DRAINING;
}
static snd_pcm_state_t snd_pcm_get_state(struct snd_pcm_substream *s) { return s->runtime->state; }
static void __snd_pcm_set_state(struct snd_pcm_runtime *r, snd_pcm_state_t state) { r->state = state; }
#define snd_pcm_trigger_tstamp(s) ((void)(s))
#define snd_pcm_timer_notify(s, e) ((void)(s))
'''

GLUE = r'''
static int snd_pcm_stop(struct snd_pcm_substream *s, snd_pcm_state_t state)
{
	int ret = snd_pcm_pre_stop(s, state);

	if (ret)
		return ret;
	snd_pcm_do_stop(s, state);
	snd_pcm_post_stop(s, state);
	return 0;
}
'''

CHECKS = r'''
static int dcpaud_void_start(struct snd_pcm_substream *s)
{
	dcpaud_substream_card(s)->void_running = true;
	return 0;
}
static int dcp_pcm_native_start(struct snd_pcm_substream *s, int cmd)
{
	struct dcp_audio *d = s->pcm->private_data;

	if (!dcpaud_connection_up(dcpaud_substream_card(s)))
		return -EPIPE;
	if (d->silence_running) {
		d->silence_running = false;
		pm--;
	}
	d->link_started = d->stream_dma = true;
	return snd_dmaengine_pcm_trigger(s, cmd);
}
/* STOP and sync_stop of the classic service: the DMA ends, the reference goes. */
static int classic_sync_stop(struct snd_pcm_substream *s)
{
	struct dcpaud_card *c = dcpaud_substream_card(s);

	pm -= c->pm_held;
	c->pm_held = false;
	return 0;
}
static const struct snd_pcm_ops classic = { dcp_pcm_prepare, dcp_pcm_trigger, classic_sync_stop };
static const struct snd_pcm_ops native = { dcp_pcm_native_prepare, dcp_pcm_native_trigger,
					   dcp_pcm_native_sync_stop };

static struct device dev;
static struct dma_chan chan;
static struct snd_jack jack;
static struct snd_kcontrol eld_ctl;
static struct dcpaud_card card_priv;
static struct snd_card card = { &card_priv };
static struct snd_pcm pcm = { &audio, &card };
static unsigned char buffer[64];
static struct snd_pcm_runtime rt;
static struct snd_pcm_substream sub = { &pcm, &rt };
static const char *scenario;
static int failures;

#define CHECK(x) do { if (!(x)) {						\
	printf("FAIL line %d (%s, %s link: %s, state %d)\n", __LINE__, scenario,	\
	       audio.native_link ? "native" : "classic", #x, rt.state);		\
	failures++; } } while (0)

static int do_prepare(void)
{
	int ret;

	if (rt.state == SNDRV_PCM_STATE_SUSPENDED)
		snd_pcm_stop(&sub, SNDRV_PCM_STATE_SETUP);
	ret = snd_pcm_pre_prepare(&sub, 0);
	if (ret)
		return ret;
	if (rt.stop_operating) {
		rt.stop_operating = false;
		sub.ops->sync_stop(&sub);
	}
	ret = sub.ops->prepare(&sub);
	run_once(&during_prepare);
	if (!ret)
		rt.state = SNDRV_PCM_STATE_PREPARED;
	return ret;
}
static int do_start(void)
{
	int ret;

	if (rt.state != SNDRV_PCM_STATE_PREPARED)
		return -EBADFD;
	rt.trigger_master = &sub;
	ret = sub.ops->trigger(&sub, SNDRV_PCM_TRIGGER_START);
	if (ret) {
		if (ret == -EPIPE)
			rt.state = SNDRV_PCM_STATE_XRUN;
		sub.ops->trigger(&sub, SNDRV_PCM_TRIGGER_STOP);
		rt.stop_operating = true;
		return ret;
	}
	rt.state = SNDRV_PCM_STATE_RUNNING;
	return 0;
}
static void do_suspend(void)
{
	sub.ops->trigger(&sub, SNDRV_PCM_TRIGGER_SUSPEND);
	sub.ops->sync_stop(&sub);
	rt.state = SNDRV_PCM_STATE_SUSPENDED;
}

/* PipeWire's wakeups: alsa_recover() when the stream does not run. Failed calls. */
static int wakeups(int n)
{
	int errors = 0;

	while (n--) {
		if (snd_pcm_running(&sub))
			continue;
		if (rt.state == SNDRV_PCM_STATE_DISCONNECTED || rt.state == SNDRV_PCM_STATE_OPEN)
			errors++;
		else
			snd_pcm_stop(&sub, SNDRV_PCM_STATE_SETUP);
		errors += do_prepare() < 0;
		errors += do_start() < 0;
	}
	return errors;
}
static void plug(bool on)
{
	static const u8 eld[DCPAUD_ELD_SIZE] = { 1 };

	dcpaud_report_hotplug(&audio, on, on ? eld : NULL);
	/* dcpaud_stale_work(): an idle link goes with its service */
	if (!on && !audio.dma_cleared)
		dcpaud_link_teardown(&audio);
}
/* The display holds a link for its new sink before a stream does (native only). */
static void hold_link(void)
{
	if (!audio.native_link || audio.link_prepared || audio.link_started || audio.stream_dma)
		return;
	audio.link_prepared = audio.link_started = audio.silence_running = true;
	pm++;
}
static void replug(void) { plug(true); hold_link(); }
static void pull(void) { plug(false); }
static void bounce(void) { pull(); replug(); }
static bool heard(void) { return rt.state == SNDRV_PCM_STATE_RUNNING && dma_on && !card_priv.void_running &&
				 sound_on == audio.connection_cookie; }
static bool void_plays(void) { return rt.state == SNDRV_PCM_STATE_RUNNING && !dma_on && card_priv.void_running; }

/* A PCM opened and configured, with a sink or without one */
static void open_pcm(const char *name, bool is_native, bool plugged)
{
	scenario = name;
	pm = 0;
	dma_on = sink_refuses = refuse_once = dcpaud_link_on = false;
	during_read = during_prepare = NULL;
	bad_dma = sound_on = 0;
	stray_stops = 0;
	memset(&audio, 0, sizeof(audio));
	memset(&card_priv, 0, sizeof(card_priv));
	audio = (struct dcp_audio){ .dev = &dev, .dcp_dev = &dev, .card = &card, .chan = &chan,
		.native_link = is_native, .connected = plugged, .connection_cookie = 5 };
	card_priv = (struct dcpaud_card){ .dcpaud = &audio, .jack = &jack, .eld_ctl = &eld_ctl,
		.substream = &sub, .runtime_live = true, .open_unplugged = !plugged, .open_cookie = 5 };
	rt = (struct snd_pcm_runtime){ .state = SNDRV_PCM_STATE_SETUP, .channels = 2, .rate = 48000,
		.dma_area = buffer, .dma_bytes = sizeof(buffer), .private_data = &chan };
	sub.ops = is_native ? &native : &classic;
	dma_configured = plugged;
}

static void matrix(bool is_native)
{
	int i;

	open_pcm("unplug and replug", is_native, true);
	CHECK(wakeups(1) == 0 && heard() && pm == 1);
	plug(false);
	CHECK(rt.state != SNDRV_PCM_STATE_DISCONNECTED);
	CHECK(jack.status == 0);
	i = wakeups(300);	/* ten seconds of the report's error loop */
	printf("%s link: %d errors in 300 wakeups without the display\n",
	       is_native ? "native" : "classic", i);
	CHECK(i == 0);
	CHECK(void_plays() && pm == 0);
	plug(true);
	hold_link();
	CHECK(wakeups(2) == 0 && heard() && pm == 1);
	CHECK(jack.status == SND_JACK_AVOUT && !bad_dma);

	open_pcm("ten short drops", is_native, true);
	wakeups(1);
	for (i = 0; i < 10; i++) {
		plug(false);
		CHECK(wakeups(i % 3) == 0);
		plug(true);
		CHECK(wakeups(2) == 0 && heard() && pm == 1);
	}

	open_pcm("back before the program woke up", is_native, true);
	wakeups(1);
	plug(false);
	plug(true);
	CHECK(wakeups(1) == 0 && heard() && pm == 1);

	open_pcm("prepared, not started", is_native, true);
	CHECK(do_prepare() == 0);
	plug(false);
	plug(true);
	do_start();	/* refused, or the stream would play into the void with a sink there */
	CHECK(wakeups(2) == 0 && heard());

	open_pcm("moved to the new sink already", is_native, true);
	wakeups(1);
	plug(false);
	audio.connected = true;	/* the program wakes up while the hotplug is reported */
	audio.connection_cookie++;
	CHECK(wakeups(1) == 0 && heard());
	audio.connected = false;
	audio.connection_cookie--;
	plug(true);
	CHECK(heard());

	open_pcm("configured while no sink was there", is_native, true);
	wakeups(1);
	plug(false);
	CHECK(wakeups(1) == 0);
	dma_configured = false;
	plug(true);
	CHECK(wakeups(2) == 0 && heard() && !bad_dma);

	open_pcm("another sink that refuses the format", is_native, true);
	wakeups(1);
	plug(false);
	wakeups(1);
	sink_refuses = true;
	plug(true);
	CHECK(wakeups(300) == 0 && void_plays());

	open_pcm("sleep, sink back after the wake", is_native, true);
	wakeups(1);
	do_suspend();
	plug(false);
	CHECK(rt.state == SNDRV_PCM_STATE_SUSPENDED);
	plug(true);
	CHECK(wakeups(1) == 0 && heard() && pm == 1);

	open_pcm("sleep, display gone at the wake", is_native, true);
	wakeups(1);
	do_suspend();
	plug(false);
	CHECK(wakeups(300) == 0 && void_plays());
	plug(true);
	CHECK(wakeups(2) == 0 && heard() && pm == 1);

	open_pcm("held link of the new sink", is_native, true);
	wakeups(1);
	plug(false);
	wakeups(1);
	plug(true);
	hold_link();
	snd_pcm_stop(&sub, SNDRV_PCM_STATE_SETUP);
	sub.ops->sync_stop(&sub);
	CHECK(audio.silence_running == is_native);

	/* ALSA runs the prepare without the stream lock: the display can move meanwhile. */
	open_pcm("back during the prepare", is_native, true);
	wakeups(1);
	plug(false);
	during_prepare = replug;
	CHECK(wakeups(1) <= 1 && !void_plays() && !stray_stops);
	CHECK(wakeups(2) == 0 && heard() && pm == 1);

	open_pcm("bounce during the prepare", is_native, true);
	wakeups(1);
	plug(false);
	plug(true);
	during_prepare = bounce;
	CHECK(wakeups(1) <= 1 && !void_plays() && !stray_stops);
	CHECK(wakeups(2) == 0 && heard() && pm == 1);

	open_pcm("gone while its elements are read", is_native, true);
	wakeups(1);
	plug(false);
	plug(true);
	during_read = pull;
	CHECK(wakeups(3) == 0 && void_plays() && pm == 0);
	replug();
	CHECK(wakeups(2) == 0 && heard() && pm == 1);

	open_pcm("bounce while its elements are read", is_native, true);
	wakeups(1);
	plug(false);
	plug(true);
	during_read = bounce;
	CHECK(do_prepare() == 0);
	CHECK(do_start() < 0);
	snd_pcm_stop(&sub, SNDRV_PCM_STATE_SETUP);
	sub.ops->sync_stop(&sub);
	rt.stop_operating = false;
	CHECK(audio.silence_running == is_native && !stray_stops);
	CHECK(wakeups(2) == 0 && heard() && pm == 1);

	open_pcm("another sink while the format was refused", is_native, true);
	wakeups(1);
	plug(false);
	plug(true);
	sink_refuses = refuse_once = true;
	during_read = bounce;
	CHECK(wakeups(1) <= 1);
	CHECK(wakeups(2) == 0 && heard() && pm == 1);

	open_pcm("bounce during the open", is_native, true);
	card_priv.runtime_live = false;
	bounce();
	card_priv.runtime_live = true;
	CHECK(wakeups(2) <= 1 && heard() && pm == 1);

	open_pcm("gone with its own link prepared", is_native, true);
	CHECK(do_prepare() == 0);
	dcpaud_report_hotplug(&audio, false, NULL);	/* the stale work has not run yet */
	sub.ops->sync_stop(&sub);
	CHECK(!audio.link_prepared);

	open_pcm("opened without a sink", is_native, false);
	CHECK(wakeups(1) == 0 && void_plays());
	plug(true);
	CHECK(void_plays());
	plug(false);
	CHECK(void_plays());

	open_pcm("closed", is_native, true);
	card_priv.runtime_live = false;
	plug(false);
	CHECK(rt.state == SNDRV_PCM_STATE_SETUP);
}

int main(void)
{
	matrix(false);
	matrix(true);
	if (failures)
		return 1;
	puts("PASS a stream survives its sink's unplug and plays to the next one");
	return 0;
}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = parser.parse_args()

    source = (ROOT / AUDIO).read_text()
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        assert source.count(old) == 1, args.mutation
        source = source.replace(old, new)
    pcm = (ROOT / PCM).read_text()

    code = HARNESS
    for name in ('snd_pcm_pre_stop', 'snd_pcm_do_stop', 'snd_pcm_post_stop', 'snd_pcm_pre_prepare'):
        code += function(pcm, name)
    code += GLUE
    for name in ('dcpaud_substream_card', 'dcpaud_connection_up', 'dcpaud_no_sink', 'dcpaud_take_kept',
                 'dcp_pcm_prepare', 'dcp_pcm_trigger', 'dcp_pcm_native_prepare',
                 'dcp_pcm_native_trigger', 'dcp_pcm_native_sync_stop', 'dcpaud_report_hotplug'):
        code += function(source, name)
    code += CHECKS
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / 'check.c'
        path.write_text(code)
        subprocess.run(['clang', '-std=gnu11', '-Wall', '-Werror', '-Wno-unused-function',
                        '-fsanitize=address,undefined', str(path),
                        '-o', str(path.with_suffix(''))], check=True)
        sys.exit(subprocess.run([str(path.with_suffix(''))], timeout=60).returncode)


if __name__ == '__main__':
    main()
