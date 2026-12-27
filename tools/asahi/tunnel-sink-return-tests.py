#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Replay a monitor that drops HPD and raises it again on a live DP tunnel.

The way from the DP IN adapter's HPD event to the reconnect of the link is
compiled from the production bodies (dcp_tb_event_work(),
dcp_typec_sink_returned(), dcp_crtc_poweroff(), dcp_typec_crtc_turned_off(),
dcp_queue_typec_reconnect_locked(), dcp_typec_reconnect_work() and the session
checks) against host mocks. The firmware reports each HPD change it is sent,
and the desktop turns the CRTC of a disconnected display off and lights a
connected one.

- HPD low and high again with the tunnel up, as a monitor switched to another
  input and back: the link is connected again and the display lit, any number
  of times;
- HPD back before the desktop acted: passed to the firmware as before;
- a display the desktop only turned off is not woken by its monitor's HPD;
- a tunnel that went, a stopped or crashed pipeline and a pipe with a
  lifecycle of its own are not connected.

Each negative control puts one piece back as it was, or drops it; the replay
must then fail.
"""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import os
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DRM = ROOT / 'drivers/gpu/drm/apple'
SOURCES = {'dcp': (DRM / 'dcp.c').read_text(),
           'tunnel': (DRM / 'dcp-fabric-tunnel.c').read_text(),
           'session': (DRM / 'dcp-fabric-session.h').read_text()}
FUNCTIONS = [
    ('session', 'dcp_fabric_callback_valid'), ('session', 'dcp_fabric_session_valid'),
    ('dcp', 'dcp_session_locked'), ('dcp', 'dcp_session_valid_locked'),
    ('dcp', 'dcp_connect_session_valid_locked'), ('dcp', 'dcp_typec_sessionless'),
    ('dcp', 'dcp_queue_typec_reconnect_locked'), ('dcp', 'dcp_typec_reconnect_work'),
    ('dcp', 'dcp_typec_crtc_turned_off'), ('dcp', 'dcp_typec_sink_returned'),
    ('dcp', 'dcp_typec_keep_dptx_on_dpms'), ('dcp', 'dcp_crtc_poweroff'),
    ('tunnel', 'dcp_tb_event_work'),
]
# A tree without the fix has no such function: the replay fails, not the build.
OPTIONAL = {'dcp_typec_sink_returned'}

CALL = '\t\tif (changed && hpd && dcp_typec_sink_returned(dcp)) {'
# name -> (source, old, new)
MUTATIONS = {
    # The HPD of a returned sink is dropped, as before.
    'dropped': ('tunnel', CALL, '\t\tif (false) {'),
    # HPD low connects a display too.
    'on-hpd-low': ('tunnel', CALL, '\t\tif (changed && dcp_typec_sink_returned(dcp)) {'),
    # The CRTC stays marked as turned off: the reconnect refuses to wake it.
    'crtc-still-off': ('dcp', '\tWRITE_ONCE(dcp->typec_crtc_off, false);\n'
                       '\tdcp->typec_reconnect_recovery = true;\n',
                       '\tdcp->typec_reconnect_recovery = true;\n'),
    # A display that was only turned off is woken by its monitor.
    'wakes-dpms': ('dcp', '\tif (!connector || READ_ONCE(connector->connected) ||\n'
                   '\t    !dcp->typec_work_enabled', '\tif (!connector ||\n\t    !dcp->typec_work_enabled'),
    # A stopped pipeline is connected.
    'stopped': ('dcp', '\t    !dcp->typec_work_enabled || dcp->ext_idle_paused ||\n'
                '\t    READ_ONCE(dcp->crashed) || !dcp->typec_cable_connected ||\n'
                '\t    READ_ONCE(dcp->typec_follow_retiring) || dcp->dptxport[0].connected)',
                '\t    !dcp->typec_cable_connected || dcp->dptxport[0].connected)'),
    # A pipe with a lifecycle of its own is connected.
    'own-lifecycle': ('dcp', '\tif (dcp->external_native || dcp_is_retained_external(dcp))\n'
                      '\t\treturn false;\n\tguard(mutex)(&dcp->hpd_mutex);\n\tif (!connector',
                      '\tguard(mutex)(&dcp->hpd_mutex);\n\tif (!connector'),
}


def function(text, name):
    match = re.search(r'^(?:static\s+)?(?:inline\s+)?(?:bool|int|void|struct dcp_fabric_session)\s+' +
                      re.escape(name) + r'\([^;{]*?\)\n\{', text, re.M | re.S)
    if not match and name in OPTIONAL:
        return ''
    assert match, name
    pos = text.index('{', match.start()) + 1
    depth = 1
    while depth:
        depth += (text[pos] == '{') - (text[pos] == '}')
        pos += 1
    return text[match.start():pos] + '\n'


PRE = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint64_t u64;
typedef uint32_t u32;
typedef int64_t s64;
typedef s64 ktime_t;
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define container_of(ptr, type, member) ((type *)((char *)(ptr) - offsetof(type, member)))
#define dev_info(dev, ...) log_none(dev, __VA_ARGS__)
#define dev_warn(dev, ...) log_none(dev, __VA_ARGS__)
#define dev_err(dev, ...) log_none(dev, __VA_ARGS__)
#define dev_dbg(dev, ...) log_none(dev, __VA_ARGS__)
static void log_none(const void *dev, const char *fmt, ...) { (void)dev; (void)fmt; }
static unsigned long jiffies = 1000;
static ktime_t ktime_get(void) { return jiffies; }
static s64 ktime_ms_delta(ktime_t a, ktime_t b) { return a - b; }
static unsigned long msecs_to_jiffies(unsigned int ms) { return ms; }
#define DPTX_RECONNECT_DELAY 1000
#define DPTX_RECONNECT_RETRIES 5

struct mutex { int held; };
typedef struct mutex spinlock_t;
static struct mutex *lock_take(struct mutex *m) { assert(!m->held); m->held = 1; return m; }
static void lock_drop(struct mutex **m) { assert((*m)->held); (*m)->held = 0; }
#define CAT2(a, b) a##b
#define CAT(a, b) CAT2(a, b)
#define guard(kind) struct mutex *__attribute__((cleanup(lock_drop))) CAT(guard_, __COUNTER__) = lock_take
#define scoped_guard(kind, lock) \
	for (bool CAT(once_, __LINE__) = true; CAT(once_, __LINE__);) \
		for (struct mutex *CAT(sg_, __LINE__) __attribute__((cleanup(lock_drop))) = \
		     lock_take(lock); CAT(once_, __LINE__); CAT(once_, __LINE__) = false)
#define lockdep_assert_held(l) assert((l)->held)
#define test_and_clear_bit(n, p) ({ bool __o = *(p) >> (n) & 1; *(p) &= ~(1ul << (n)); __o; })

struct work_struct { int unused; };
struct delayed_work { struct work_struct work; bool pending; };
#define to_delayed_work(w) container_of(w, struct delayed_work, work)
static void *system_freezable_wq, *system_unbound_wq;
static bool mod_delayed_work(void *wq, struct delayed_work *w, unsigned long delay)
{ bool was = w->pending; (void)wq; (void)delay; w->pending = true; return was; }
static bool delayed_work_pending(struct delayed_work *w) { return w->pending; }
static bool cancel_delayed_work(struct delayed_work *w) { bool was = w->pending; w->pending = false; return was; }
static bool cancel_delayed_work_sync(struct delayed_work *w) { return cancel_delayed_work(w); }
static bool queue_work(void *wq, struct work_struct *w) { (void)wq; (void)w; abort(); }

enum { DCP_FIRMWARE_V_13_5 = 13, DCP_FIRMWARE_H17P = 17, DCP_FIRMWARE_V_27_0 = 27 };
enum { DCP_TB_EVENT_IRQ_HPD, DCP_TB_EVENT_HPD };
struct platform_device { int unused; };
struct apple_epic_service { int unused; };
struct dptx_port { bool connected, enabled; struct apple_epic_service *service; };
struct apple_connector { bool connected; };
struct apple_dcp_typec_route { bool tunnel; u64 tunnel_generation; };
struct apple_dcp {
	void *dev, *avep, *hdmi_hpd, *dptxep;
	int fw_compat;
	struct { bool external_processor; } hw;
	struct mutex hpd_mutex, tb_lock, tb_event_lock, external_lock, hdmi_off_lock;
	spinlock_t relink_lock;
	struct { int unused; } relink;
	struct dptx_port dptxport[2];
	struct { bool active; } split;
	struct apple_connector *connector, *typec_connector;
	struct apple_dcp_typec_route *active_typec_route, *tb_event_route;
	u64 tb_generation, tb_event_generation, typec_generation, external_crtc_generation;
	u64 typec_unplugs, crtc_unplugs;
	unsigned long tb_events;
	bool tb_event_hpd;
	unsigned int tb_irq_hpd_count, tb_hpd_count;
	ktime_t tb_irq_hpd_last;
	bool typec_cable_connected, typec_crtc_off, typec_work_enabled, typec_follow_retiring;
	bool ext_idle_paused, crashed, external_native, retained, usb4_output;
	bool ext_relinking, ext26_pm_preparing, external_stopped, external_stop_deferred;
	bool hdmi_off_ready, hdmi_crtc_off, t6041_ext_idle, typec_reconnect_recovery;
	int external_error;
	struct dcp_fabric_session typec_reconnect_session;
	u32 typec_reconnect_generation;
	unsigned int typec_reconnect_tries;
	struct delayed_work typec_reconnect_wq, placeholder_edid_wq, swap_watchdog_wq;
	struct work_struct tb_event_work, ext26_blank_work;
	struct { int done; } typec_iomfb_hpd_ready;
};
static struct apple_dcp dcp;
static void *platform_get_drvdata(struct platform_device *p) { (void)p; return &dcp; }

/* This pipeline: a Type-C output behind a Thunderbolt DP tunnel. */
static bool dcp_is_typec_output(struct apple_dcp *d) { (void)d; return true; }
static bool dcp_is_usb4_output(struct apple_dcp *d) { return d->usb4_output; }
static bool dcp_is_retained_external(struct apple_dcp *d) { return d->retained; }
static bool dcp_uses_t6020_tunnel_flow(struct apple_dcp *d) { (void)d; return false; }
static bool dcp_t8132_ext_hw(struct apple_dcp *d) { (void)d; return false; }
static bool dcp_hib_gated(struct apple_dcp *d) { (void)d; return false; }
static bool iomfb_is_m4(struct apple_dcp *d) { (void)d; return false; }
static bool dcp_is_ext26(struct apple_dcp *d) { (void)d; return false; }
static bool dcp_uses_soft_dpms(struct apple_dcp *d) { (void)d; return false; }
static bool dcp_h17g_panel(struct apple_dcp *d) { (void)d; return false; }
static bool dcp_t6041_dpms_capable(struct apple_dcp *d) { (void)d; return false; }

/* Outside this path. */
static void dcp_hdcp_quiesce(struct apple_dcp *d) { (void)d; }
static void dcp_clamshell_crtc(struct apple_dcp *d, bool on) { (void)d; (void)on; }
static void av_service_disconnect(struct apple_dcp *d) { (void)d; }
static void afk_late_replies_wake(void *ep) { (void)ep; }
static void dcp_announce_kick(struct apple_dcp *d) { (void)d; }
static void reinit_completion(void *c) { (void)c; }
static bool _dcp_poweroff(struct apple_dcp *d, bool gone) { (void)d; (void)gone; return true; }
static int dcp_dptx_connect_tile(struct apple_dcp *d) { (void)d; return 0; }
#define dcp_relink_link_up(r, g, now) ((void)(r), (void)(g), (void)(now))
static int dcp_backlight_dpms(struct apple_dcp *d, bool on) { (void)d; (void)on; abort(); }
static int iomfb_m4_blank(struct apple_dcp *d) { (void)d; abort(); }
static void iomfb_v27_idle_cache_cancel(struct apple_dcp *d) { (void)d; abort(); }
static void iomfb_edr_wind_down_v27(struct apple_dcp *d) { (void)d; abort(); }
static void iomfb_blank_h17p(struct apple_dcp *d) { (void)d; abort(); }
static void iomfb_present_lost(struct apple_dcp *d, bool off) { (void)d; (void)off; abort(); }
static bool dcp_dpms_power_off(struct apple_dcp *d) { (void)d; abort(); }
static bool dcp_typec_fw_unplug_wait(struct apple_dcp *d) { (void)d; abort(); }
static int dcp_external_stop_locked(struct apple_dcp *d, u64 g) { (void)d; (void)g; abort(); }
static void dcp_external_crtc_released(struct apple_dcp *d) { (void)d; abort(); }
static void dcp_external_retry(struct apple_dcp *d, const char *why, int e, unsigned int ms)
{ (void)d; (void)why; (void)e; (void)ms; abort(); }
static int gpiod_get_value_cansleep(void *g) { (void)g; abort(); }
static void disconnected_hpd_event(struct apple_connector *c) { (void)c; abort(); }
static void dcp_ext_idle_kick(struct apple_dcp *d) { (void)d; abort(); }

/*
 * The firmware: it reports the HPD it is sent on a connected port. The host
 * ignores the unplug of a CRTC turned off with its cable attached
 * (dcpep_cb_hotplug()).
 */
static bool fw_hpd;
static unsigned int connects;
static void fw_reports(bool on)
{
	if (on == fw_hpd)
		return;
	fw_hpd = on;
	if (!on && dcp.typec_crtc_off && dcp.typec_cable_connected)
		return;
	dcp.connector->connected = on;
}
static bool dptx_service_available(struct dptx_port *p) { return p->service; }
static int dptxport_set_hpd(struct apple_epic_service *s, bool on) { assert(s); fw_reports(on); return 0; }
static int dptxport_sink_irq(struct apple_epic_service *s) { assert(s); return 0; }
static int dcp_dptx_disconnect(struct apple_dcp *d, u32 port) { d->dptxport[port].connected = false; return 0; }
static bool dcp_connect_session_valid_locked(struct apple_dcp *d, const struct dcp_fabric_session *s,
					     bool cable, bool recovery);
static int dcp_dptx_connect_raw(struct apple_dcp *d, u32 port, bool *retryable,
				const struct dcp_fabric_session *session, bool cable, bool recovery,
				bool cold, bool *released_low)
{
	(void)retryable; (void)cold; (void)released_low;
	scoped_guard(mutex, &d->hpd_mutex) {
		if (!dcp_connect_session_valid_locked(d, session, cable, recovery))
			return -ESTALE;
		if (d->dptxport[port].connected)
			return 0;
		d->dptxport[port].connected = true;
	}
	connects++;
	fw_reports(true);
	return 0;
}
static int dcp_dptx_connect(struct apple_dcp *d, u32 port)
{ return dcp_dptx_connect_raw(d, port, NULL, NULL, false, false, false, NULL); }
'''

CASES = r'''
static struct platform_device pdev;
static struct apple_connector monitor;
static struct apple_epic_service service;
static struct apple_dcp_typec_route route;
static bool crtc_on;

/* What the desktop does on a hotplug event, and dcp_poweron()'s part in it. */
static void desktop(void)
{
	if (crtc_on && !monitor.connected) {
		crtc_on = false;
		dcp_crtc_poweroff(&pdev);
	} else if (!crtc_on && monitor.connected) {
		crtc_on = true;
		dcp.typec_crtc_off = false;
		dcp_dptx_connect(&dcp, 0);
	}
}
static void run_reconnect(void)
{
	if (!dcp.typec_reconnect_wq.pending)
		return;
	dcp.typec_reconnect_wq.pending = false;
	dcp_typec_reconnect_work(&dcp.typec_reconnect_wq.work);
}
/* The DP IN adapter's HPD changed (apple_dcp_tb_dp_event()). */
static void hpd(bool on)
{
	dcp.tb_event_route = &route;
	dcp.tb_event_generation = route.tunnel_generation;
	dcp.tb_event_hpd = on;
	dcp.tb_events |= 1ul << DCP_TB_EVENT_HPD;
	dcp_tb_event_work(&dcp.tb_event_work);
}
/* A monitor behind a dock, lit. */
static void lit(int fw)
{
	memset(&dcp, 0, sizeof(dcp));
	route = (struct apple_dcp_typec_route){ .tunnel = true, .tunnel_generation = 7 };
	dcp.fw_compat = fw;
	dcp.usb4_output = true;
	dcp.connector = dcp.typec_connector = &monitor;
	dcp.active_typec_route = &route;
	dcp.tb_generation = 7;
	dcp.typec_generation = 1;
	dcp.typec_cable_connected = dcp.typec_work_enabled = true;
	dcp.dptxport[0] = (struct dptx_port){ .connected = true, .enabled = true, .service = &service };
	monitor.connected = crtc_on = fw_hpd = true;
	connects = 0;
}
static bool shown(void) { return crtc_on && monitor.connected && dcp.dptxport[0].connected && fw_hpd; }
/* ... and switched to another input: unplugged for the desktop, its CRTC off. */
static void switched_away(int fw)
{
	lit(fw);
	hpd(false);
	assert(!monitor.connected);
	desktop();
	assert(!crtc_on && !dcp.dptxport[0].connected && dcp.typec_crtc_off);
	run_reconnect();
	assert(!connects && !monitor.connected);
}

int main(void)
{
	static const int firmware[] = { DCP_FIRMWARE_V_13_5, DCP_FIRMWARE_V_27_0 };

	for (unsigned int i = 0; i < 2; i++) {
		switched_away(firmware[i]);
		for (unsigned int again = 1; again <= 3; again++) {
			hpd(true);
			run_reconnect();
			desktop();
			assert(shown() && "the monitor is back and its picture is not");
			assert(connects == again && !dcp.typec_crtc_off);
			hpd(false);
			desktop();
			assert(!crtc_on);
		}
	}
	puts("ok input switched away and back, tunnel up: the picture comes back each time");

	lit(DCP_FIRMWARE_V_13_5);
	hpd(false);
	hpd(true);
	assert(monitor.connected && !dcp.typec_reconnect_wq.pending);
	desktop();
	assert(shown() && !connects);
	puts("ok HPD back before the desktop acted: passed to the firmware, nothing reconnected");

	lit(DCP_FIRMWARE_V_13_5);
	crtc_on = false;
	dcp_crtc_poweroff(&pdev);
	assert(monitor.connected && dcp.typec_crtc_off && !dcp.dptxport[0].connected);
	hpd(false);
	hpd(true);
	assert(!dcp.typec_reconnect_wq.pending && dcp.typec_crtc_off && !connects);
	desktop();
	assert(shown() && connects == 1);
	puts("ok display turned off: not woken by its monitor's HPD, back with its CRTC");

	switched_away(DCP_FIRMWARE_V_13_5);
	hpd(true);
	dcp.typec_generation++;
	dcp.tb_generation = 0;
	dcp.typec_cable_connected = false;
	run_reconnect();
	assert(!connects);
	switched_away(DCP_FIRMWARE_V_13_5);
	dcp.tb_generation = 0;
	hpd(true);
	assert(!dcp.typec_reconnect_wq.pending);
	puts("ok tunnel gone before or after the event: not connected");

	/* It goes again before it is connected: only its next return connects it. */
	switched_away(DCP_FIRMWARE_V_13_5);
	hpd(false);
	assert(!dcp.typec_reconnect_wq.pending && !connects);
	hpd(true);
	assert(dcp.typec_reconnect_wq.pending);
	puts("ok HPD low with no link up: nothing connected");

	for (unsigned int i = 0; i < 6; i++) {
		switched_away(DCP_FIRMWARE_V_13_5);
		dcp.typec_work_enabled = i != 0;
		dcp.ext_idle_paused = i == 1;
		dcp.crashed = i == 2;
		dcp.typec_follow_retiring = i == 3;
		dcp.external_native = i == 4;
		dcp.retained = i == 5;
		hpd(true);
		assert(!dcp.typec_reconnect_wq.pending && dcp.typec_crtc_off);
	}
	puts("ok stopped, paused, crashed, moving or self-recovering pipeline: left alone");
	puts("PASS a monitor's HPD low and high on a live DP tunnel");
	return 0;
}
'''


def build(tmp, name, sources):
    unit = PRE.replace('struct platform_device {', 'struct dcp_fabric_session { u64 generation, cookie; };\n'
                       'struct platform_device {', 1)
    unit += ''.join(function(sources[src], fn) for src, fn in FUNCTIONS) + CASES
    c = Path(tmp) / (name + '.c')
    binary = Path(tmp) / name
    c.write_text(unit)
    subprocess.run([os.environ.get('CC', 'cc'), '-std=gnu11', '-O1', '-g', '-Wall', '-Wextra', '-Werror',
                    '-Wno-unused-parameter', '-Wno-unused-function', '-Wno-unused-variable',
                    '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
                    str(c), '-o', str(binary)], check=True)
    return subprocess.run([str(binary)], capture_output=True, text=True)


def main():
    with tempfile.TemporaryDirectory(prefix='tunnel-sink-return-') as tmp:
        run = build(tmp, 'production', SOURCES)
        sys.stdout.write(run.stdout)
        sys.stderr.write(run.stderr)
        if run.returncode:
            raise SystemExit(1)

        def mutate(item):
            name, (src, old, new) = item
            assert SOURCES[src].count(old) == 1, 'stale mutation: ' + name
            broken = build(tmp, name, {**SOURCES, src: SOURCES[src].replace(old, new)})
            assert broken.returncode and 'Assertion' in broken.stderr, 'mutation survived: ' + name
            return name

        with ThreadPoolExecutor(max_workers=2) as pool:
            for name in pool.map(mutate, MUTATIONS.items()):
                print('PASS negative control:', name)


if __name__ == '__main__':
    main()
