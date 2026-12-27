#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Test brcmfmac escan timeout work cancellation across abort, scan start, and suspend."""
import argparse
import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / 'drivers/net/wireless/broadcom/brcm80211/brcmfmac'


def function(source, name):
    match = re.search(
        r'^(?:static\s+)?(?:void|bool|int|s32|u32)\s*\n?' + name + r'\([^;]*?\)\s*\{',
        source, re.M)
    if not match:
        raise ValueError('Missing function ' + name)
    end = source.index('{', match.start()) + 1
    depth = 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[match.start():end] + '\n'


def define(source, name):
    match = re.search(r'^#define\s+' + name + r'\s+(.*)$', source, re.M)
    if not match:
        raise ValueError('Missing define ' + name)
    return '#define %s %s\n' % (name, match.group(1))


PREFIX = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int32_t s32;

#define BIT(n) (1UL << (n))
#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
#define timer_container_of(v, t, m) container_of(t, typeof(*(v)), m)
#define READ_ONCE(x) (*(const volatile typeof(x) *)&(x))
#define WRITE_ONCE(x, val) (*(volatile typeof(x) *)&(x) = (val))

static unsigned int xchg_calls;
#define xchg(ptr, v) ({ \
	typeof(*(ptr)) __old = *(ptr); \
	*(ptr) = (v); \
	xchg_calls++; \
	__old; \
})

#define brcmf_dbg(...) ((void)0)
#define bphy_err(drvr, ...) do { (void)(drvr); timer_err_logs++; } while (0)
#define bphy_info_once(drvr, ...) ((void)(drvr))

#define NUM_NL80211_BANDS 3
#define NL80211_BAND_2GHZ 0
#define NL80211_BAND_5GHZ 1
#define NL80211_BAND_6GHZ 2
#define U32_MAX UINT32_MAX
#define clamp_t(t, v, lo, hi) ((t)(v) < (lo) ? (lo) : ((t)(v) > (hi) ? (hi) : (t)(v)))
#define BRCMF_VNDR_IE_PRBREQ_FLAG 1
#define P2PAPI_BSSCFG_DEVICE 0
#define P2PAPI_BSSCFG_PRIMARY 1
#define BRCMF_C_SCAN 50
#define BRCMF_C_DOWN 3
#define BRCMF_FEAT_PNO 1
#define BRCMF_FEAT_WOWL 2
#define BRCMF_FEAT_LPAS 3
#define WLAN_REASON_UNSPECIFIED 1
#define PM_SUSPEND_TO_IDLE 1
#define WL_ESCAN_STATE_IDLE 0
#define WL_ESCAN_STATE_SCANNING 1

enum {
	BRCMF_SCAN_STATUS_BUSY = 0,
	BRCMF_SCAN_STATUS_ABORT = 1,
	BRCMF_SCAN_STATUS_SUPPRESS = 2,
};

enum {
	BRCMF_VIF_STATUS_READY = 0,
	BRCMF_VIF_STATUS_CONNECTING = 1,
	BRCMF_VIF_STATUS_CONNECTED = 2,
};

/* WEDGE_DEFINE */

struct work_struct {
	bool queued;
	unsigned int cancels;
};
struct timer_list {
	bool pending;
	unsigned long expires;
	unsigned int deletes;
};
struct completion { bool done; };
struct wireless_dev { int iftype; };
struct ieee80211_supported_band { int n_channels; };
struct brcmf_cfg80211_info;
struct wiphy {
	struct ieee80211_supported_band *bands[3];
	struct brcmf_cfg80211_info *cfg;
};
struct cfg80211_scan_request {
	struct wireless_dev *wdev;
	u32 n_channels;
	int n_ssids;
	const void *ie;
	int ie_len;
};
struct cfg80211_scan_info {
	bool aborted;
};
struct cfg80211_wowlan {
	bool any;
	bool magic_pkt;
};
struct brcmf_pub;
struct brcmf_cfg80211_vif {
	struct wireless_dev wdev;
	unsigned long sme_state;
	struct brcmf_if *ifp;
	struct brcmf_cfg80211_vif *next;
	struct completion link_down;
	bool up;
};
struct brcmf_if {
	struct brcmf_pub *drvr;
	struct brcmf_cfg80211_vif *vif;
	struct net_device *ndev;
};
struct net_device {
	struct brcmf_if *ifp;
};
struct brcmf_bus {
	bool dark_held;
	bool wowl_s2idle_only;
	bool wowl_deep_relay;
	bool wowl_transport;
	bool wowl_wake;
};
struct brcmf_scan_param_handler {
	void *(*get_struct_for_request)(struct brcmf_cfg80211_info *, u32 *,
					struct cfg80211_scan_request *);
};
struct brcmf_pub {
	struct brcmf_bus *bus_if;
	struct brcmf_cfg80211_info *config;
	struct brcmf_scan_param_handler scan_param_handler;
};
typedef s32 (*escan_run_fn)(struct brcmf_cfg80211_info *, struct brcmf_if *,
			    struct cfg80211_scan_request *);
struct escan_info {
	u32 escan_state;
	struct brcmf_if *ifp;
	escan_run_fn run;
};
struct brcmf_cfg80211_info {
	struct brcmf_pub *pub;
	struct wiphy *wiphy;
	unsigned long scan_status;
	struct cfg80211_scan_request *scan_request;
	u32 int_escan_map;
	bool scan_busy_deferred;
	struct escan_info escan_info;
	struct timer_list escan_timeout;
	struct work_struct escan_timeout_work;
	struct {
		struct { struct brcmf_cfg80211_vif *vif; } bss_idx[2];
	} p2p;
	struct { struct brcmf_cfg80211_vif *first; } vif_list;
	void *pno;
	bool radio_downed;
	bool suspended;
};

#define list_for_each_entry(v, h, m) for ((v) = (h)->first; (v); (v) = (v)->next)

static struct wiphy wiphy;
static struct brcmf_bus bus;
static struct brcmf_pub pub;
static struct brcmf_cfg80211_info cfg;
static struct brcmf_cfg80211_vif vif;
static struct brcmf_if ifp;
static struct net_device ndev;

static unsigned long jiffies = 100;
static int pm_suspend_target_state = PM_SUSPEND_TO_IDLE;
static unsigned int timer_err_logs;
static unsigned int inform_bss_calls;
static unsigned int fw_scan_abort_cmds;
static unsigned int mpc_calls;
static unsigned int scan_done_calls;
static bool last_scan_aborted;
static struct cfg80211_scan_request *last_scan_done_req;
static unsigned int sched_scan_results_calls;
static unsigned int do_escan_calls;
static int do_escan_err;
static bool wedge_idle_val;
static bool reenter_on_fw_abort;
static bool suspended_radio_touched;

static inline bool test_bit(int b, const unsigned long *p) { return (*p >> b) & 1UL; }
static inline void set_bit(int b, unsigned long *p) { *p |= BIT(b); }
static inline void clear_bit(int b, unsigned long *p) { *p &= ~BIT(b); }
static inline bool test_and_clear_bit(int b, unsigned long *p)
{
	bool was = test_bit(b, p);
	clear_bit(b, p);
	return was;
}
static inline unsigned long __ffs(unsigned long word)
{
	unsigned long num = 0;
	while ((word & 1UL) == 0) {
		word >>= 1;
		num++;
	}
	return num;
}
static inline unsigned long msecs_to_jiffies(unsigned long ms) { return ms; }
static inline void kfree(const void *p) { free((void *)p); }
static inline struct brcmf_cfg80211_info *wiphy_to_cfg(struct wiphy *w) { return w->cfg; }
static inline struct wiphy *cfg_to_wiphy(struct brcmf_cfg80211_info *c) { return c->wiphy; }
static inline struct net_device *cfg_to_ndev(struct brcmf_cfg80211_info *c) { (void)c; return &ndev; }
static inline struct brcmf_if *netdev_priv(struct net_device *n) { return n->ifp; }
static inline bool check_vif_up(struct brcmf_cfg80211_vif *v) { return v->up; }
static inline void reinit_completion(struct completion *c) { c->done = false; }
static inline unsigned long wait_for_completion_timeout(struct completion *c, unsigned long t)
{
	(void)c;
	(void)t;
	return 1;
}

static void mod_timer(struct timer_list *t, unsigned long expires)
{
	t->pending = true;
	t->expires = expires;
}
static int timer_delete_sync(struct timer_list *t)
{
	bool was = t->pending;
	t->pending = false;
	t->deletes++;
	return was;
}
static bool schedule_work(struct work_struct *w)
{
	w->queued = true;
	return true;
}
static bool cancel_work_sync(struct work_struct *w)
{
	bool was = w->queued;
	w->queued = false;
	w->cancels++;
	return was;
}

static void *stub_scan_abort_struct(struct brcmf_cfg80211_info *c, u32 *len,
				    struct cfg80211_scan_request *req)
{
	(void)c;
	(void)req;
	*len = 4;
	return calloc(1, 4);
}

s32 brcmf_notify_escan_complete(struct brcmf_cfg80211_info *cfg,
				struct brcmf_if *ifp, bool aborted,
				bool fw_abort);

static s32 brcmf_fil_cmd_data_set(struct brcmf_if *i, u32 cmd, void *data, u32 len)
{
	(void)i;
	(void)data;
	(void)len;
	if (cmd == BRCMF_C_SCAN) {
		if (cfg.radio_downed || cfg.suspended)
			suspended_radio_touched = true;
		fw_scan_abort_cmds++;
		if (reenter_on_fw_abort) {
			reenter_on_fw_abort = false;
			brcmf_notify_escan_complete(&cfg, i, false, false);
		}
	}
	return 0;
}

static s32 brcmf_fil_cmd_int_set(struct brcmf_if *i, u32 cmd, u32 val)
{
	(void)i;
	(void)cmd;
	(void)val;
	return 0;
}

static void brcmf_scan_config_mpc(struct brcmf_if *i, u32 mpc)
{
	(void)i;
	(void)mpc;
	if (cfg.radio_downed || cfg.suspended)
		suspended_radio_touched = true;
	mpc_calls++;
}

static u64 brcmf_pno_find_reqid_by_bucket(void *pno, u32 bucket)
{
	(void)pno;
	return bucket + 1;
}

static void cfg80211_sched_scan_results(struct wiphy *w, u64 reqid)
{
	(void)w;
	(void)reqid;
	sched_scan_results_calls++;
}

static void cfg80211_scan_done(struct cfg80211_scan_request *req,
			       struct cfg80211_scan_info *info)
{
	scan_done_calls++;
	last_scan_done_req = req;
	last_scan_aborted = info->aborted;
}

static s32 brcmf_inform_bss(struct brcmf_cfg80211_info *c)
{
	(void)c;
	if (cfg.radio_downed || cfg.suspended)
		suspended_radio_touched = true;
	inform_bss_calls++;
	return 0;
}

static s32 brcmf_run_escan(struct brcmf_cfg80211_info *c, struct brcmf_if *i,
			   struct cfg80211_scan_request *r)
{
	(void)c;
	(void)i;
	(void)r;
	return 0;
}

static s32 brcmf_p2p_scan_prep(struct wiphy *w, struct cfg80211_scan_request *r,
			       struct brcmf_cfg80211_vif *v)
{
	(void)w;
	(void)r;
	(void)v;
	return 0;
}

static s32 brcmf_vif_set_mgmt_ie(struct brcmf_cfg80211_vif *v, s32 flag,
				 const void *ie, u32 len)
{
	(void)v;
	(void)flag;
	(void)ie;
	(void)len;
	return 0;
}

static s32 brcmf_do_escan(struct brcmf_if *i, struct cfg80211_scan_request *r)
{
	(void)r;
	do_escan_calls++;
	cfg.escan_info.ifp = i;
	cfg.escan_info.escan_state = WL_ESCAN_STATE_SCANNING;
	return do_escan_err;
}

static bool brcmf_wedge_idle(struct brcmf_cfg80211_info *c)
{
	(void)c;
	return wedge_idle_val;
}

static void brcmf_ps_nap_pause(struct brcmf_cfg80211_info *c) { (void)c; }
static bool brcmf_feat_is_enabled(struct brcmf_if *i, int f) { (void)i; (void)f; return false; }
static int brcmf_cfg80211_sched_scan_stop(struct wiphy *w, struct net_device *n, u64 r)
{
	(void)w; (void)n; (void)r; return 0;
}
static void brcmf_bus_wowl_config(struct brcmf_bus *b, bool en) { (void)b; (void)en; }
static bool brcmf_link_down(struct brcmf_cfg80211_vif *v, u16 r, bool lg)
{
	(void)v; (void)r; (void)lg; return false;
}
static void brcmf_set_mpc(struct brcmf_if *i, int mpc) { (void)i; (void)mpc; }
static int brcmf_configure_wowl(struct brcmf_cfg80211_info *c, struct brcmf_if *i,
				struct cfg80211_wowlan *w) { (void)c; (void)i; (void)w; return 0; }
static int brcmf_configure_lpas(struct brcmf_cfg80211_info *c, struct brcmf_if *i,
				struct cfg80211_wowlan *w) { (void)c; (void)i; (void)w; return 0; }

/* SCAN_TIMEOUT_HELPER */
"""

MAIN = r"""
static void reset_state(void)
{
	memset(&wiphy, 0, sizeof(wiphy));
	memset(&bus, 0, sizeof(bus));
	memset(&pub, 0, sizeof(pub));
	memset(&cfg, 0, sizeof(cfg));
	memset(&vif, 0, sizeof(vif));
	memset(&ifp, 0, sizeof(ifp));
	memset(&ndev, 0, sizeof(ndev));

	wiphy.cfg = &cfg;
	pub.bus_if = &bus;
	pub.config = &cfg;
	pub.scan_param_handler.get_struct_for_request = stub_scan_abort_struct;
	cfg.pub = &pub;
	cfg.wiphy = &wiphy;
	cfg.escan_info.ifp = &ifp;
	cfg.vif_list.first = &vif;
	vif.up = true;
	vif.sme_state = BIT(BRCMF_VIF_STATUS_READY);
	vif.ifp = &ifp;
	ifp.drvr = &pub;
	ifp.vif = &vif;
	ifp.ndev = &ndev;
	ndev.ifp = &ifp;

	timer_err_logs = 0;
	inform_bss_calls = 0;
	fw_scan_abort_cmds = 0;
	mpc_calls = 0;
	scan_done_calls = 0;
	last_scan_aborted = false;
	last_scan_done_req = NULL;
	sched_scan_results_calls = 0;
	do_escan_calls = 0;
	do_escan_err = 0;
	wedge_idle_val = false;
	reenter_on_fw_abort = false;
	suspended_radio_touched = false;
	xchg_calls = 0;
}

static void flush_queued_work(void)
{
	if (cfg.escan_timeout_work.queued) {
		cfg.escan_timeout_work.queued = false;
		brcmf_cfg80211_escan_timeout_worker(&cfg.escan_timeout_work);
	}
}

int main(void)
{
	unsigned int controls = 0;
	struct cfg80211_scan_request req1 = { .wdev = &vif.wdev, .n_channels = 14 };
	struct cfg80211_scan_request req2 = { .wdev = &vif.wdev, .n_channels = 24 };

	/* 1. Suspend while scan is BUSY and timeout work is already queued. */
	reset_state();
	assert(brcmf_cfg80211_scan(&wiphy, &req1) == 0);
	brcmf_escan_timeout(&cfg.escan_timeout);
	assert(cfg.escan_timeout_work.queued);
	assert(brcmf_cfg80211_suspend(&wiphy, NULL) == 0);
	assert(!cfg.escan_timeout.pending);
	assert(!cfg.escan_timeout_work.queued);
	assert(scan_done_calls == 1 && last_scan_aborted && last_scan_done_req == &req1);
	assert(cfg.radio_downed && cfg.suspended);
	flush_queued_work();
	assert(!suspended_radio_touched);
	controls++;

	/*
	 * 2. Suspend after scan finished normally (BUSY == 0), while a timeout
	 * work item queued just before completion is still pending on system_wq.
	 */
	reset_state();
	assert(brcmf_cfg80211_scan(&wiphy, &req1) == 0);
	brcmf_escan_timeout(&cfg.escan_timeout);
	assert(cfg.escan_timeout_work.queued);
	assert(brcmf_notify_escan_complete(&cfg, &ifp, false, false) == 0);
	assert(!test_bit(BRCMF_SCAN_STATUS_BUSY, &cfg.scan_status));
	assert(cfg.escan_timeout_work.queued);
	assert(brcmf_cfg80211_suspend(&wiphy, NULL) == 0);
	assert(!cfg.escan_timeout_work.queued);
	assert(cfg.radio_downed && cfg.suspended);
	flush_queued_work();
	assert(!suspended_radio_touched);
	assert(inform_bss_calls == 0 && fw_scan_abort_cmds == 0);
	controls++;

	/*
	 * 3. Stale timeout worker executes while idle after scan already finished
	 * (e.g. already dequeued by kworker before cancel_work_sync).
	 */
	reset_state();
	assert(brcmf_cfg80211_scan(&wiphy, &req1) == 0);
	brcmf_escan_timeout(&cfg.escan_timeout);
	assert(brcmf_notify_escan_complete(&cfg, &ifp, false, false) == 0);
	inform_bss_calls = fw_scan_abort_cmds = mpc_calls = 0;
	brcmf_cfg80211_escan_timeout_worker(&cfg.escan_timeout_work);
	assert(inform_bss_calls == 0);
	assert(fw_scan_abort_cmds == 0);
	assert(mpc_calls == 0);
	assert(scan_done_calls == 1);
	controls++;

	/*
	 * 4. Stale timeout work from scan #1 must be cancelled before scan #2
	 * starts so it cannot abort the brand-new scan #2.
	 */
	reset_state();
	assert(brcmf_cfg80211_scan(&wiphy, &req1) == 0);
	brcmf_escan_timeout(&cfg.escan_timeout);
	assert(brcmf_notify_escan_complete(&cfg, &ifp, false, false) == 0);
	assert(cfg.escan_timeout_work.queued);
	assert(brcmf_cfg80211_scan(&wiphy, &req2) == 0);
	assert(!cfg.escan_timeout_work.queued);
	flush_queued_work();
	assert(test_bit(BRCMF_SCAN_STATUS_BUSY, &cfg.scan_status));
	assert(cfg.scan_request == &req2);
	assert(scan_done_calls == 1);
	controls++;

	/*
	 * 5. Stale timeout work from scan #1 must also be cancelled before an
	 * internal PNO escan starts when BUSY is clear.
	 */
	reset_state();
	assert(brcmf_cfg80211_scan(&wiphy, &req1) == 0);
	brcmf_escan_timeout(&cfg.escan_timeout);
	assert(brcmf_notify_escan_complete(&cfg, &ifp, false, false) == 0);
	assert(cfg.escan_timeout_work.queued);
	assert(brcmf_start_internal_escan(&ifp, 0x1, &req2) == 0);
	assert(!cfg.escan_timeout_work.queued);
	flush_queued_work();
	assert(test_bit(BRCMF_SCAN_STATUS_BUSY, &cfg.scan_status));
	assert(cfg.int_escan_map == 0x1);
	controls++;

	/*
	 * 6. Re-entrant completion during FW scan abort must not double-report
	 * int_escan_map results, and both scan_request and int_escan_map must
	 * be claimed atomically via xchg().
	 */
	reset_state();
	assert(brcmf_start_internal_escan(&ifp, 0x3, &req1) == 0);
	reenter_on_fw_abort = true;
	xchg_calls = 0;
	assert(brcmf_notify_escan_complete(&cfg, &ifp, true, true) == 0);
	assert(sched_scan_results_calls == 0);
	assert(cfg.int_escan_map == 0);
	assert(xchg_calls >= 2);
	controls++;

	/* 7. Legitimate foreground scan timeout still reports BSSes and aborts. */
	reset_state();
	assert(brcmf_cfg80211_scan(&wiphy, &req1) == 0);
	brcmf_escan_timeout(&cfg.escan_timeout);
	assert(timer_err_logs == 1);
	flush_queued_work();
	assert(inform_bss_calls == 1);
	assert(fw_scan_abort_cmds == 1);
	assert(mpc_calls == 1);
	assert(scan_done_calls == 1 && last_scan_aborted && last_scan_done_req == &req1);
	assert(!test_bit(BRCMF_SCAN_STATUS_BUSY, &cfg.scan_status));
	controls++;

	/* 8. Deferred busy-refusal timeout still completes without FW abort or error log. */
	reset_state();
	do_escan_err = -EBUSY;
	wedge_idle_val = true;
	assert(brcmf_cfg80211_scan(&wiphy, &req1) == 0);
	assert(cfg.scan_busy_deferred);
	brcmf_escan_timeout(&cfg.escan_timeout);
	assert(timer_err_logs == 0);
	flush_queued_work();
	assert(inform_bss_calls == 0);
	assert(fw_scan_abort_cmds == 0);
	assert(scan_done_calls == 1 && last_scan_aborted && last_scan_done_req == &req1);
	assert(!cfg.scan_busy_deferred);
	assert(!test_bit(BRCMF_SCAN_STATUS_BUSY, &cfg.scan_status));
	controls++;

	/* 9. brcmf_abort_scanning() drains timer and work even when idle. */
	reset_state();
	cfg.escan_timeout.pending = true;
	cfg.escan_timeout_work.queued = true;
	brcmf_abort_scanning(&cfg);
	assert(!cfg.escan_timeout.pending);
	assert(!cfg.escan_timeout_work.queued);
	assert(fw_scan_abort_cmds == 0);
	controls++;

	printf("PASS %u escan-timeout-cancel controls\n", controls);
	return 0;
}
"""


MUTATIONS = {
    'drop-abort-cancel-work': (
        'brcmf_abort_scanning',
        '\tcancel_work_sync(&cfg->escan_timeout_work);\n',
        '',
    ),
    'restore-suspend-busy-guard': (
        'brcmf_cfg80211_suspend',
        '\tbrcmf_abort_scanning(cfg);',
        '\tif (test_bit(BRCMF_SCAN_STATUS_BUSY, &cfg->scan_status))\n\t\tbrcmf_abort_scanning(cfg);',
    ),
    'drop-worker-guard': (
        'brcmf_cfg80211_escan_timeout_worker',
        '\tif (!test_bit(BRCMF_SCAN_STATUS_BUSY, &cfg->scan_status) ||\n'
        '\t    (!READ_ONCE(cfg->scan_request) && !READ_ONCE(cfg->int_escan_map)))\n'
        '\t\treturn;\n',
        '',
    ),
    'drop-scan-cancel-work': (
        'brcmf_cfg80211_scan',
        '\tcancel_work_sync(&cfg->escan_timeout_work);\n',
        '',
    ),
    'drop-internal-cancel-work': (
        'brcmf_start_internal_escan',
        '\t} else {\n\t\tcancel_work_sync(&cfg->escan_timeout_work);\n\t}',
        '\t}',
    ),
    'drop-xchg-claim': (
        'brcmf_notify_escan_complete',
        '\tscan_request = xchg(&cfg->scan_request, NULL);\n'
        '\tint_escan_map = xchg(&cfg->int_escan_map, 0);\n',
        '\tscan_request = cfg->scan_request;\n'
        '\tcfg->scan_request = NULL;\n'
        '\tint_escan_map = cfg->int_escan_map;\n'
        '\tcfg->int_escan_map = 0;\n',
    ),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path)
    parser.add_argument('--cfg', type=Path, default=DRIVER / 'cfg80211.c')
    parser.add_argument('--mutation', choices=sorted(MUTATIONS))
    parser.add_argument('--json', action='store_true')
    args = parser.parse_args()

    cfg_src = args.cfg.read_text()
    helper = re.sub(r'^#include.*\n', '', (args.cfg.parent / 'scan_timeout.h').read_text(), flags=re.M)
    wedge = define((args.cfg.parent / 'join_wedge.h').read_text(), 'BRCMF_WEDGE_BUSY_ABORT_MS')

    names = [
        'brcmf_notify_escan_complete',
        'brcmf_abort_scanning',
        'brcmf_cfg80211_escan_timeout_worker',
        'brcmf_escan_timeout',
        'brcmf_cfg80211_scan',
        'brcmf_start_internal_escan',
        'brcmf_cfg80211_suspend',
    ]
    funcs = {n: function(cfg_src, n) for n in names}

    if args.mutation:
        fn, old, new = MUTATIONS[args.mutation]
        if old not in funcs[fn]:
            raise RuntimeError(f'Mutation {args.mutation!r} target not found in {fn}')
        funcs[fn] = funcs[fn].replace(old, new, 1)

    source = (
        PREFIX.replace('/* WEDGE_DEFINE */', wedge).replace('/* SCAN_TIMEOUT_HELPER */', helper)
        + '\n'.join(funcs[n] for n in names)
        + MAIN
    )

    def run(out):
        out.mkdir(parents=True, exist_ok=True)
        cfile = out / 'escan-timeout.c'
        exe = out / 'escan-timeout'
        cfile.write_text(source)
        comp = subprocess.run(
            ['cc', '-std=gnu11', '-O1', '-g', '-Wall', '-Wextra', '-Werror',
             '-Wno-unused-function', '-Wno-unused-variable', '-Wno-unused-parameter', '-Wno-sign-compare',
             '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
             '-o', str(exe), str(cfile)],
            capture_output=True, text=True,
        )
        if comp.returncode != 0:
            sys.stderr.write(comp.stderr)
            return comp.returncode
        res = subprocess.run([str(exe)], capture_output=True, text=True)
        receipt = {
            'exit': res.returncode,
            'stdout': res.stdout.strip(),
            'stderr': res.stderr.strip(),
            'mutation': args.mutation,
        }
        (out / 'results.json').write_text(json.dumps(receipt, indent=2) + '\n')
        if args.json:
            print(json.dumps(receipt))
        else:
            if res.stdout:
                sys.stdout.write(res.stdout)
            if res.stderr:
                sys.stderr.write(res.stderr)
        return res.returncode

    if args.out:
        sys.exit(run(args.out))
    with tempfile.TemporaryDirectory(prefix='brcmf-escan-timeout-') as tmp:
        sys.exit(run(Path(tmp)))


if __name__ == '__main__':
    main()
