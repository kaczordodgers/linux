#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Fail brcmf_apsta_add_vif() before and after IF_ADD, then remove what is still listed."""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / 'drivers/net/wireless/broadcom/brcm80211/brcmfmac'

CORE = ('brcmf_net_detach', 'brcmf_del_if', 'brcmf_remove_interface')
CFG80211 = ('brcmf_alloc_vif', 'brcmf_free_vif', 'brcmf_cfg80211_free_vif', 'vif_event_equals',
            'brcmf_cfg80211_arm_vif_event', 'brcmf_cfg80211_vif_event_armed',
            'brcmf_cfg80211_wait_vif_event', 'brcmf_notify_vif_event', 'brcmf_apsta_add_vif')


def function(source, name):
    match = re.search(r'^(?:static )?(?:inline )?[\w ]+[ *]%s\([^;{]*?\)\n\{.*?^\}\n' % name,
                      source, re.M | re.S)
    if not match:
        raise ValueError('Missing function %s' % name)
    return match.group(0)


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
typedef uint32_t u32;
typedef int32_t s32;
typedef unsigned long ulong;
typedef int spinlock_t;

#define ETH_ALEN 6
#define IS_ERR(p) ((uintptr_t)(p) >= (uintptr_t)-4095)
#define PTR_ERR(p) ((long)(intptr_t)(p))
#define ERR_PTR(e) ((void *)(intptr_t)(e))
#define WARN_ON(c) ({ assert(!(c)); false; })
#define kzalloc_obj(o) calloc(1, sizeof(o))
#define kfree free
#define strscpy(d, s, n) snprintf(d, n, "%s", s)
#define bphy_err(d, ...) ((void)(d))
#define brcmf_dbg(...) ((void)0)
#define init_completion(c) ((void)(c))
#define brcmf_init_prof(p) ((void)(p))
#define spin_lock(l) ((void)(l))
#define spin_unlock(l) ((void)(l))
#define rtnl_lock() ((void)0)
#define rtnl_unlock() ((void)0)
#define wake_up(w) ((void)(w))
#define SET_NETDEV_DEV(n, d) ((void)(d))
#define wiphy_dev(w) (w)
#define netdev_priv(n) ((void *)(n)->priv)
#define netif_stop_queue(n) ((void)(n)->name[0])

struct list_head { struct list_head *next, *prev; };
#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
#define list_for_each_entry(p, h, m) \
	for (p = container_of((h)->next, __typeof__(*p), m); &p->m != (h); \
	     p = container_of(p->m.next, __typeof__(*p), m))
static void list_add_tail(struct list_head *n, struct list_head *h)
{
	n->prev = h->prev;
	n->next = h;
	h->prev->next = n;
	h->prev = n;
}
static void list_del(struct list_head *n)
{
	n->next->prev = n->prev;
	n->prev->next = n->next;
}

enum nl80211_iftype { NL80211_IFTYPE_STATION = 2, NL80211_IFTYPE_AP = 3 };
enum { NETREG_UNINITIALIZED, NETREG_REGISTERED };
enum { BRCMF_E_IF_ADD = 1, BRCMF_E_IF_DEL, BRCMF_E_IF_CHANGE };
enum { BRCMF_FEAT_MBSS };
#define BRCMF_BSSIDX_INVALID (-1)
#define BRCMF_VIF_EVENT_TIMEOUT 1500

struct wiphy { struct brcmf_cfg80211_info *cfg; };
struct vif_params { u8 macaddr[ETH_ALEN]; };
struct wireless_dev { struct wiphy *wiphy; struct net_device *netdev; enum nl80211_iftype iftype; };
struct net_device {
	char name[16];
	int reg_state;
	const void *netdev_ops;
	struct wireless_dev *ieee80211_ptr;
	_Alignas(16) char priv[];
};
struct brcmf_cfg80211_vif {
	struct brcmf_if *ifp;
	struct wireless_dev wdev;
	int profile, mgmt_tx, link_down, join_cancel_done;
	struct list_head list;
	bool mbss;
};
struct brcmf_cfg80211_vif_event {
	int vif_wq;
	spinlock_t vif_event_lock;
	u8 action;
	struct brcmf_cfg80211_vif *vif;
};
struct brcmf_pub {
	struct brcmf_cfg80211_info *config;
	struct brcmf_if *iflist[4];
	s32 if2bss[4];
};
struct brcmf_if {
	struct brcmf_pub *drvr;
	struct brcmf_cfg80211_vif *vif;
	struct net_device *ndev;
	int ifidx;
	s32 bsscfgidx;
};
struct brcmf_cfg80211_info {
	struct wiphy *wiphy;
	struct brcmf_pub *pub;
	struct brcmf_cfg80211_vif_event vif_event;
	struct list_head vif_list;
};
struct brcmf_event_msg { int unused; };
struct brcmf_if_event { u8 ifidx, action, flags, bsscfgidx; };

static struct wiphy wiphy;
static struct brcmf_pub drvr;
static struct brcmf_cfg80211_info cfg;
static struct net_device *pri_ndev;
static const int brcmf_netdev_ops_pri;

#define wiphy_to_cfg(w) ((w)->cfg)
#define cfg_to_ndev(c) ((void)(c), pri_ndev)

/* What the firmware does with one request for an interface. */
static struct {
	bool add_before_reply;	/* IF_ADD is handled while the command waits. */
	bool change_after_add;	/* An IF_CHANGE replaces the action of that IF_ADD. */
	bool add_after_wait;	/* IF_ADD is handled between the end of the wait and the disarm. */
	bool remove_fails;
	int reply;
} fw;
static unsigned int live_ndevs, live_vifs, removals;

static void firmware_event(u8 action);

#define wait_event_timeout(wq, cond, timeout) ({ \
	long __ret = (cond) ? 1 : 0; \
	(void)(wq); (void)(timeout); \
	if (!__ret && fw.add_after_wait) { \
		fw.add_after_wait = false; \
		firmware_event(BRCMF_E_IF_ADD); \
	} \
	__ret; })

static struct brcmf_if *brcmf_get_ifp(struct brcmf_pub *d, int i) { return d->iflist[i]; }
static bool brcmf_feat_is_enabled(struct brcmf_if *i, int f) { (void)i; (void)f; return true; }
static void brcmf_netdev_stop(struct net_device *n) { (void)n; }
static void brcmf_bus_update_link_active(struct brcmf_pub *d) { (void)d; }
static void brcmf_proto_del_if(struct brcmf_pub *d, struct brcmf_if *i) { (void)d; (void)i; }
static void brcmf_p2p_ifp_removed(struct brcmf_if *i, bool l) { (void)i; (void)l; abort(); }
static void brcmf_btcoex_vif_removed(struct brcmf_cfg80211_info *c, struct brcmf_cfg80211_vif *v)
{
	(void)c; (void)v;
}
static void brcmf_cfg80211_free_vif(struct net_device *n);
static void free_netdev(struct net_device *n)
{
	live_ndevs--;
	free(n);
}
static void unregister_netdev(struct net_device *n)
{
	brcmf_cfg80211_free_vif(n);
	free_netdev(n);
}
#define cfg80211_unregister_netdevice unregister_netdev

static struct net_device *new_ndev(s32 idx)
{
	struct net_device *n = calloc(1, sizeof(*n) + sizeof(struct brcmf_if));
	struct brcmf_if *ifp = netdev_priv(n);

	*ifp = (struct brcmf_if){ .drvr = &drvr, .ndev = n, .ifidx = idx, .bsscfgidx = idx };
	drvr.iflist[idx] = ifp;
	drvr.if2bss[idx] = idx;
	return n;
}
static int brcmf_net_attach(struct brcmf_if *ifp, bool locked)
{
	assert(locked);
	ifp->ndev->reg_state = NETREG_REGISTERED;
	return 0;
}

static int request(void)
{
	if (fw.add_before_reply)
		firmware_event(BRCMF_E_IF_ADD);
	if (fw.change_after_add)
		firmware_event(BRCMF_E_IF_CHANGE);
	return fw.reply;
}
static int brcmf_cfg80211_request_sta_if(struct brcmf_if *i, u8 *m) { (void)i; (void)m; return request(); }
static int brcmf_cfg80211_request_ap_if(struct brcmf_if *i) { (void)i; return request(); }
static s32 brcmf_fil_bsscfg_data_set(struct brcmf_if *ifp, const char *name, void *d, u32 l)
{
	(void)d; (void)l;
	assert(ifp->bsscfgidx == 1 && !strcmp(name, "interface_remove"));
	removals++;
	if (fw.remove_fails)
		return -EIO;
	firmware_event(BRCMF_E_IF_DEL);
	return 0;
}
"""

MAIN = r"""
/* What brcmf_fweh_handle_if_event() does with an event. */
static void firmware_event(u8 action)
{
	struct brcmf_if_event ev = { .ifidx = 1, .bsscfgidx = 1, .action = action };
	struct brcmf_event_msg msg = {};
	struct brcmf_if *ifp;
	bool armed = false;

	if (action == BRCMF_E_IF_ADD) {
		assert(!drvr.iflist[1]);
		new_ndev(1);
		live_ndevs++;
	}
	ifp = drvr.iflist[1];
	if (!ifp)
		return;
	if (action == BRCMF_E_IF_DEL)
		armed = brcmf_cfg80211_vif_event_armed(&cfg);
	brcmf_notify_vif_event(ifp, &msg, &ev);
	if (action == BRCMF_E_IF_DEL && !armed && drvr.iflist[1] == ifp)
		brcmf_remove_interface(ifp, false);
}

static const struct {
	const char *name;
	__typeof__(fw) fw;
	int err;
	unsigned int removals;
} cases[] = {
	{ "created", { .add_before_reply = true }, 0, 0 },
	{ "refused", { .reply = -EBADE }, -EBADE, 0 },
	{ "no event", { .reply = 0 }, -EIO, 0 },
	{ "event, then no reply", { .add_before_reply = true, .reply = -EIO }, -EIO, 1 },
	{ "event as the wait ends", { .add_after_wait = true }, -EIO, 1 },
	{ "event hidden by the next one", { .add_before_reply = true, .change_after_add = true }, -EIO, 1 },
	{ "event, then dead firmware",
	  { .add_before_reply = true, .reply = -EIO, .remove_fails = true }, -EIO, 1 },
};

int main(void)
{
	static const enum nl80211_iftype types[] = { NL80211_IFTYPE_STATION, NL80211_IFTYPE_AP };
	unsigned int i, t, run = 0;

	for (t = 0; t < 2; t++) {
		for (i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
			struct vif_params params = {};
			struct wireless_dev *wdev;
			struct list_head *l;
			bool listed;

			fprintf(stderr, "case: %s, type %d\n", cases[i].name, types[t]);
			memset(&drvr, 0, sizeof(drvr));
			memset(&cfg, 0, sizeof(cfg));
			memset(drvr.if2bss, 0xff, sizeof(drvr.if2bss));
			wiphy.cfg = &cfg;
			drvr.config = &cfg;
			cfg.pub = &drvr;
			cfg.wiphy = &wiphy;
			cfg.vif_list.next = cfg.vif_list.prev = &cfg.vif_list;
			live_ndevs = live_vifs = removals = 0;
			fw = cases[i].fw;
			pri_ndev = new_ndev(0);

			wdev = brcmf_apsta_add_vif(&wiphy, "wlan1", &params, types[t]);
			listed = drvr.iflist[1];

			/* The loop of brcmf_detach(): it frees an interface with its vif. */
			brcmf_remove_interface(drvr.iflist[1], false);

			assert((IS_ERR(wdev) ? PTR_ERR(wdev) : 0) == cases[i].err);
			assert(listed == !cases[i].err);
			assert(removals == cases[i].removals);
			assert(!live_ndevs && !drvr.iflist[1]);
			assert(drvr.if2bss[1] == BRCMF_BSSIDX_INVALID);
			assert(!brcmf_cfg80211_vif_event_armed(&cfg));
			for (l = cfg.vif_list.next; l != &cfg.vif_list; l = l->next)
				live_vifs++;
			assert(!live_vifs);
			free(pri_ndev);
			run++;
		}
	}

	printf("%u vif add controls passed\n", run);
	return 0;
}
"""

MUTATIONS = {
    # A failed request frees the vif under an interface that IF_ADD has listed.
    'request-frees-vif': (r'(arm_vif_event\(cfg, NULL\);\n\t\tgoto )fail_event;', r'\1fail;'),
    # So does a wait that ran out.
    'timeout-frees-vif': (r'(timeout occurred[^}]*goto )fail_event;', r'\1fail;'),
    # Nobody waits for IF_DEL, so the event worker removes the interface too.
    'remove-unarmed': (r'\t\tbrcmf_cfg80211_arm_vif_event\(cfg, vif\);\n(\t\tif \(!brcmf_fil)', r'\1'),
    # The firmware keeps the interface.
    'keep-in-firmware': (r'!brcmf_fil_bsscfg_data_set\(ifp, "interface_remove", NULL, 0\)', 'false'),
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path)
    parser.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = parser.parse_args()

    core = (DRIVER / 'core.c').read_text()
    cfg80211 = (DRIVER / 'cfg80211.c').read_text()
    functions = {name: function(cfg80211, name) for name in CFG80211}
    functions.update((name, function(core, name)) for name in CORE)
    if args.mutation:
        add_vif, applied = re.subn(*MUTATIONS[args.mutation], functions['brcmf_apsta_add_vif'], count=1)
        if not applied:
            raise SystemExit('mutation %s did not apply' % args.mutation)
        functions['brcmf_apsta_add_vif'] = add_vif
    # Declare all of them first: the order in the driver spans two files.
    protos = '\n'.join(body.split('\n{', 1)[0] + ';' for body in functions.values()
                       if 'brcmf_cfg80211_free_vif(' not in body.split('\n{', 1)[0])
    body = '\n'.join(functions.values()).replace('void brcmf_cfg80211_free_vif(struct net_device *ndev)',
                                                 'static void brcmf_cfg80211_free_vif(struct net_device *ndev)')

    def run(out):
        out.mkdir(parents=True, exist_ok=True)
        src = out / 'controls.c'
        src.write_text(PREFIX + protos + '\n' + body + MAIN)
        exe = out / 'controls'
        subprocess.run(['clang', '-std=gnu11', '-O1', '-g', '-fsanitize=address,undefined',
                        '-fno-sanitize-recover=all', str(src), '-o', str(exe)], check=True)
        res = subprocess.run([str(exe)], capture_output=True, text=True,
                             env=dict(os.environ, ASAN_OPTIONS='abort_on_error=1:detect_leaks=0'))
        receipt = {'exit': res.returncode, 'stdout': res.stdout, 'stderr': res.stderr,
                   'limits': 'One thread: the events come at fixed points. No real firmware, '
                             'netdev or cfg80211.'}
        (out / 'results.json').write_text(json.dumps(receipt, indent=2) + '\n')
        print(json.dumps(receipt))
        return res.returncode

    if args.out:
        raise SystemExit(run(args.out))
    with tempfile.TemporaryDirectory(prefix='brcmf-vif-add-') as tmp:
        raise SystemExit(run(Path(tmp)))


if __name__ == '__main__':
    main()
