#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Test brcmfmac reassociation failure teardown, unknown-BSS carrier, and connect error restore."""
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
        r'^(?:static\s+)?(?:void|bool|int|s32|u16|u32)\s*\n?' + name + r'\([^;]*?\)\s*\{',
        source, re.M)
    if not match:
        raise ValueError('Missing function ' + name)
    end = source.index('{', match.start()) + 1
    depth = 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[match.start():end] + '\n'


def wedge_kind(driver_dir):
    header = (driver_dir / 'join_wedge.h').read_text()
    match = re.search(r'^enum brcmf_wedge_kind \{\n.*?^\};\n', header, re.M | re.S)
    if not match:
        raise ValueError('enum brcmf_wedge_kind')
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
typedef uint16_t u16;
typedef uint32_t u32;
typedef int32_t s32;

#define BIT(n) (1UL << (n))
#define ETH_ALEN 6
#define IEEE80211_MAX_SSID_LEN 32
#define GFP_KERNEL 0
#define WLAN_REASON_UNSPECIFIED 1
#define WLAN_STATUS_SUCCESS 0
#define WLAN_STATUS_AUTH_TIMEOUT 16
#define WLAN_EID_RSN 48
#define WLAN_AKM_SUITE_SAE 0x000fac08
#define WLAN_AKM_SUITE_FT_OVER_SAE 0x000fac09
#define TLV_HDR_LEN 2
#define BRCMF_VNDR_IE_ASSOCREQ_FLAG 2
#define BRCMF_WSEC_MAX_PSK_LEN 64
#define BRCMF_C_DISASSOC 52
#define BRCMF_C_SET_SSID 26
#define BRCMF_BTCOEX_ENABLED 1
#define BRCMF_WEDGE_JOIN_ANSWER_MS 10000
#define P2PAPI_BSSCFG_PRIMARY 0
#define min_t(type, x, y) ((type)(x) < (type)(y) ? (type)(x) : (type)(y))
#define brcmf_dbg(...) ((void)0)
#define bphy_err(drvr, ...) ((void)(drvr))
#define WARN_ON(x) (!!(x))
#define smp_mb__after_atomic() __sync_synchronize()
#define msecs_to_jiffies(ms) (ms)

enum brcmf_bus_state { BRCMF_BUS_DOWN, BRCMF_BUS_UP };
enum nl80211_iftype {
	NL80211_IFTYPE_STATION = 2,
	NL80211_IFTYPE_AP = 3,
	NL80211_IFTYPE_P2P_CLIENT = 8,
};
enum ieee80211_bss_type { IEEE80211_BSS_TYPE_ESS };
enum ieee80211_privacy { IEEE80211_PRIVACY_ANY };

#define BRCMF_E_SET_SSID 0
#define BRCMF_E_DEAUTH 5
#define BRCMF_E_DEAUTH_IND 6
#define BRCMF_E_DISASSOC_IND 12
#define BRCMF_E_LINK 16
#define BRCMF_E_ROAM 19
#define BRCMF_E_PSK_SUP 46
#define BRCMF_EVENT_MSG_LINK 0x01
#define BRCMF_E_STATUS_SUCCESS 0
#define BRCMF_E_STATUS_FAIL 1
#define BRCMF_E_STATUS_TIMEOUT 2
#define BRCMF_E_STATUS_NO_NETWORKS 3
#define BRCMF_E_STATUS_FWSUP_COMPLETED 6

enum {
	BRCMF_VIF_STATUS_READY = 0,
	BRCMF_VIF_STATUS_CONNECTING = 1,
	BRCMF_VIF_STATUS_CONNECTED = 2,
	BRCMF_VIF_STATUS_DISCONNECTING = 3,
	BRCMF_VIF_STATUS_AP_CREATED = 4,
	BRCMF_VIF_STATUS_EAP_SUCCESS = 5,
	BRCMF_VIF_STATUS_ASSOC_SUCCESS = 6,
	BRCMF_VIF_STATUS_FW_LINK = 7,
	BRCMF_VIF_STATUS_OLD_LINK = 8,
};
enum { BRCMF_SCAN_STATUS_SUPPRESS = 2 };
enum brcmf_profile_fwsup {
	BRCMF_PROFILE_FWSUP_NONE,
	BRCMF_PROFILE_FWSUP_PSK,
	BRCMF_PROFILE_FWSUP_1X,
	BRCMF_PROFILE_FWSUP_SAE,
	BRCMF_PROFILE_FWSUP_ROAM,
};
enum { BRCMF_FEAT_FWSUP = 1, BRCMF_FEAT_FBT = 2, BRCMF_FEAT_OKC = 3 };

/* WEDGE_ENUM */

struct completion { bool done; };
struct wiphy { int unused; };
struct wiphy_delayed_work { int unused; };
struct ieee80211_channel { int center_freq; };
struct cfg80211_bss { int unused; };
struct brcmf_tlv { u8 id; u8 len; };
struct brcmf_vs_tlv { u8 id; u8 len; };
struct wireless_dev { int iftype; bool connected; struct wiphy *wiphy; struct net_device *netdev; };
struct brcmf_cfg80211_profile {
	u8 bssid[ETH_ALEN];
	u8 ssid[IEEE80211_MAX_SSID_LEN];
	u32 ssid_len;
	enum brcmf_profile_fwsup use_fwsup;
	bool is_ft;
	bool is_okc;
	u8 link_bssid[ETH_ALEN];
	bool link_keyed;
	bool roam_unkeyed;
};
struct brcmf_cfg80211_vif {
	struct wireless_dev wdev;
	struct brcmf_cfg80211_profile profile;
	unsigned long sme_state;
	struct completion link_down, join_cancel_done;
	bool join_reset;
	struct brcmf_if *ifp;
};
struct brcmf_cfg80211_connect_info {
	u8 *req_ie, *resp_ie;
	u32 req_ie_len, resp_ie_len;
};
struct brcmf_cfg80211_info {
	struct brcmf_pub *pub;
	struct wiphy *wiphy;
	int channel;
	unsigned long scan_status;
	struct completion vif_disabled;
	struct brcmf_cfg80211_connect_info conn;
	struct wiphy_delayed_work join_watchdog;
	struct {
		struct { struct brcmf_cfg80211_vif *vif; } bss_idx[1];
	} p2p;
};
struct brcmf_bus { enum brcmf_bus_state state; };
struct cfg80211_crypto_settings {
	u32 n_akm_suites;
	u32 akm_suites[2];
	const u8 *psk;
};
struct cfg80211_bss_selection { int unused; };
struct cfg80211_connect_params {
	struct ieee80211_channel *channel;
	struct ieee80211_channel *channel_hint;
	const u8 *bssid;
	const u8 *bssid_hint;
	const u8 *ssid;
	size_t ssid_len;
	const u8 *ie;
	size_t ie_len;
	int auth_type;
	struct cfg80211_crypto_settings crypto;
	struct cfg80211_bss_selection bss_select;
};
struct brcmf_join_param_handler {
	u32 version;
	void *(*get_struct_for_connect)(struct brcmf_cfg80211_info *, u32 *,
					struct cfg80211_connect_params *);
	void *(*get_join_from_ext_join)(void *, u32 *);
};
struct brcmf_pub {
	struct brcmf_bus *bus_if;
	struct brcmf_cfg80211_info *config;
	struct brcmf_join_param_handler join_param_handler;
};
struct brcmf_if {
	struct brcmf_pub *drvr;
	struct brcmf_cfg80211_vif *vif;
	struct net_device *ndev;
	int ifidx;
	bool is_awdl;
};
struct net_device {
	struct brcmf_if *ifp;
	bool carrier;
};
struct brcmf_event_msg {
	u16 flags;
	u32 event_code, status, reason;
	u8 addr[ETH_ALEN];
};
struct cfg80211_connect_resp_params {
	int status;
	const u8 *req_ie, *resp_ie;
	size_t req_ie_len, resp_ie_len;
	struct { const u8 *bssid; } links[1];
};

static struct wiphy wiphy;
static struct brcmf_bus bus;
static struct brcmf_pub pub;
static struct brcmf_cfg80211_info cfg;
static struct brcmf_cfg80211_vif vif;
static struct brcmf_if ifp;
static struct net_device ndev;
static struct cfg80211_bss cached_bss;

static inline bool test_bit(int b, const unsigned long *p) { return (*p >> b) & 1UL; }
static inline void set_bit(int b, unsigned long *p) { *p |= BIT(b); }
static inline void clear_bit(int b, unsigned long *p) { *p &= ~BIT(b); }
static inline bool test_and_clear_bit(int b, unsigned long *p)
{
	bool was = test_bit(b, p);
	clear_bit(b, p);
	return was;
}
static inline bool is_zero_ether_addr(const u8 *a)
{
	static const u8 z[ETH_ALEN];
	return !memcmp(a, z, ETH_ALEN);
}
static inline void eth_zero_addr(u8 *a) { memset(a, 0, ETH_ALEN); }
static inline void ether_addr_copy(u8 *d, const u8 *s) { memcpy(d, s, ETH_ALEN); }
static inline void complete(struct completion *c) { c->done = true; }
static inline struct brcmf_cfg80211_info *wiphy_to_cfg(struct wiphy *w) { (void)w; return &cfg; }
static inline struct wiphy *cfg_to_wiphy(struct brcmf_cfg80211_info *c) { return c->wiphy; }
static inline struct brcmf_if *netdev_priv(struct net_device *n) { return n->ifp; }
static inline struct brcmf_cfg80211_profile *ndev_to_prof(struct net_device *n) { return &n->ifp->vif->profile; }
static inline struct net_device *cfg_to_ndev(struct brcmf_cfg80211_info *c) { (void)c; return &ndev; }
static inline struct brcmf_cfg80211_connect_info *cfg_to_conn(struct brcmf_cfg80211_info *c) { return &c->conn; }
static inline bool check_vif_up(struct brcmf_cfg80211_vif *v) { return test_bit(BRCMF_VIF_STATUS_READY, &v->sme_state); }
static inline int ieee80211_frequency_to_channel(int f) { return f ? 36 : 0; }
static inline struct ieee80211_channel *ieee80211_get_channel(struct wiphy *w, int f) { (void)w; (void)f; return NULL; }
static inline void kfree(const void *p) { free((void *)p); }

static unsigned int connect_reports, connect_failed, connect_succeeded;
static unsigned int disconnect_reports, disassoc_cmds, pmk_clears;
static unsigned int roam_done_calls, watchdog_queues;
static bool bss_known = true;
static s32 wpa_ver_err, key_mgmt_err, join_iovar_err, set_ssid_err;
static u16 last_disconnect_reason;
static u8 last_connect_bssid[ETH_ALEN];

static bool brcmf_is_apmode(struct brcmf_cfg80211_vif *v) { return v->wdev.iftype == NL80211_IFTYPE_AP; }
static bool brcmf_is_ibssmode(struct brcmf_cfg80211_vif *v) { (void)v; return false; }
static bool brcmf_join_canceling(struct brcmf_cfg80211_vif *v) { (void)v; return false; }
static int brcmf_cancel_pending_join(struct brcmf_if *i) { (void)i; return 0; }
static bool brcmf_has_unsupported_akm(const struct cfg80211_crypto_settings *c) { (void)c; return false; }
static bool brcmf_feat_is_enabled(struct brcmf_if *i, int f) { (void)i; (void)f; return false; }
static bool brcmf_has_pmkid(const u8 *ie, size_t l) { (void)ie; (void)l; return false; }
static const struct brcmf_vs_tlv *brcmf_find_wpaie(u8 *ie, size_t l) { (void)ie; (void)l; return NULL; }
static const struct brcmf_tlv *brcmf_parse_tlvs(const void *b, int l, u32 k) { (void)b; (void)l; (void)k; return NULL; }
static s32 brcmf_vif_set_mgmt_ie(struct brcmf_cfg80211_vif *v, u32 f, const u8 *ie, size_t l) { (void)v; (void)f; (void)ie; (void)l; return 0; }
static s32 brcmf_set_wpa_version(struct net_device *n, struct cfg80211_connect_params *p) { (void)n; (void)p; return wpa_ver_err; }
static int brcmf_war_auth_type(struct brcmf_if *i, int t) { (void)i; return t; }
static s32 brcmf_set_auth_type(struct net_device *n, struct cfg80211_connect_params *p) { (void)n; (void)p; return 0; }
static s32 brcmf_set_wsec_mode(struct net_device *n, struct cfg80211_connect_params *p) { (void)n; (void)p; return 0; }
static s32 brcmf_set_key_mgmt(struct net_device *n, struct cfg80211_connect_params *p)
{
	struct brcmf_cfg80211_profile *prof = &n->ifp->vif->profile;

	(void)p;
	prof->use_fwsup = BRCMF_PROFILE_FWSUP_NONE;
	prof->is_ft = false;
	prof->is_okc = false;
	eth_zero_addr(prof->link_bssid);
	prof->link_keyed = false;
	prof->roam_unkeyed = false;
	return key_mgmt_err;
}
static s32 brcmf_set_sharedkey(struct net_device *n, struct cfg80211_connect_params *p) { (void)n; (void)p; return 0; }
static int brcmf_fwvid_set_sae_password(struct brcmf_if *i, struct cfg80211_crypto_settings *c) { (void)i; (void)c; return 0; }
static void brcmf_set_join_pref(struct brcmf_if *i, struct cfg80211_bss_selection *s) { (void)i; (void)s; }
static s32 brcmf_fil_iovar_int_set(struct brcmf_if *i, const char *n, u32 v) { (void)i; (void)n; (void)v; return 0; }
static s32 brcmf_fil_iovar_data_set(struct brcmf_if *i, const char *n, const void *d, u32 l) { (void)i; (void)n; (void)d; (void)l; return 0; }
static s32 brcmf_fil_bsscfg_data_set(struct brcmf_if *i, const char *n, void *d, u32 l) { (void)i; (void)n; (void)d; (void)l; return join_iovar_err; }
static s32 brcmf_fil_cmd_data_set(struct brcmf_if *i, u32 cmd, void *d, u32 l)
{
	(void)i; (void)d; (void)l;
	if (cmd == BRCMF_C_DISASSOC) {
		disassoc_cmds++;
		return 0;
	}
	if (cmd == BRCMF_C_SET_SSID)
		return set_ssid_err;
	return 0;
}
static int brcmf_set_pmk(struct brcmf_if *i, const u8 *k, u16 l)
{
	(void)i; (void)k;
	if (!l)
		pmk_clears++;
	return 0;
}
static int brcmf_btcoex_set_mode(struct brcmf_cfg80211_vif *v, int m, u16 d) { (void)v; (void)m; (void)d; return 0; }
static void brcmf_net_setcarrier(struct brcmf_if *i, bool on) { i->ndev->carrier = on; }
static void brcmf_proto_delete_peer(struct brcmf_pub *d, int i, u8 *a) { (void)d; (void)i; (void)a; }
static void brcmf_log_reassoc_event(struct brcmf_cfg80211_info *c, struct brcmf_if *i, const struct brcmf_event_msg *e) { (void)c; (void)i; (void)e; }
static const char *brcmf_fweh_event_name(u32 code) { (void)code; return ""; }
static void brcmf_get_assoc_ies(struct brcmf_cfg80211_info *c, struct brcmf_if *i) { (void)c; (void)i; }
static s32 brcmf_update_bss_info(struct brcmf_cfg80211_info *c, struct brcmf_if *i) { (void)c; (void)i; return 0; }
static struct cfg80211_bss *cfg80211_get_bss(struct wiphy *w, void *ch, const u8 *bssid,
					     const u8 *ssid, size_t ssid_len,
					     enum ieee80211_bss_type t,
					     enum ieee80211_privacy p)
{
	(void)w; (void)ch; (void)bssid; (void)ssid; (void)ssid_len; (void)t; (void)p;
	return bss_known ? &cached_bss : NULL;
}
static void cfg80211_put_bss(struct wiphy *w, struct cfg80211_bss *b) { (void)w; (void)b; }
static void brcmf_inform_ibss(struct brcmf_cfg80211_info *c, struct net_device *d, const u8 *a) { (void)c; (void)d; (void)a; }
static void cfg80211_ibss_joined(struct net_device *d, const u8 *a, struct ieee80211_channel *c, int g) { (void)d; (void)a; (void)c; (void)g; }
static void cfg80211_port_authorized(struct net_device *d, const u8 *a, const u8 *t, int l, int g) { (void)d; (void)a; (void)t; (void)l; (void)g; }
static s32 brcmf_notify_connect_status_ap(struct brcmf_cfg80211_info *c, struct net_device *d, const struct brcmf_event_msg *e, void *data) { (void)c; (void)d; (void)e; (void)data; return 0; }
static s32 brcmf_bss_roaming_done(struct brcmf_cfg80211_info *c, struct net_device *d, const struct brcmf_event_msg *e) { (void)c; (void)d; (void)e; roam_done_calls++; return 0; }
static void brcmf_wedge_join_started_now(struct brcmf_cfg80211_info *c, struct brcmf_cfg80211_vif *v) { (void)c; (void)v; }
static bool brcmf_wedge_join_not_taken(struct brcmf_cfg80211_info *c, struct brcmf_cfg80211_vif *v) { (void)c; (void)v; return false; }
static bool brcmf_wedge_timed_vif(struct brcmf_cfg80211_info *c, struct brcmf_cfg80211_vif *v) { (void)c; (void)v; return true; }
static enum brcmf_wedge_kind brcmf_wedge_join_result(struct brcmf_cfg80211_info *c, struct brcmf_cfg80211_vif *v, const struct brcmf_event_msg *e, const u8 *b, bool ok)
{ (void)c; (void)v; (void)e; (void)b; (void)ok; return BRCMF_WEDGE_NONE; }
static void brcmf_wedge_recover(struct brcmf_cfg80211_info *c, enum brcmf_wedge_kind k) { (void)c; (void)k; }
static void wiphy_delayed_work_queue(struct wiphy *w, struct wiphy_delayed_work *d, unsigned long t) { (void)w; (void)d; (void)t; watchdog_queues++; }

static void *stub_get_join(struct brcmf_cfg80211_info *c, u32 *sz, struct cfg80211_connect_params *p)
{
	(void)c; (void)p;
	*sz = 16;
	return calloc(1, 16);
}
static void *stub_get_fallback(void *j, u32 *sz)
{
	(void)j;
	*sz = 16;
	return calloc(1, 16);
}

/*
 * Model cfg80211's __cfg80211_connect_result() and __cfg80211_disconnected()
 * semantics: a failed connect_done clears current_bss/ssid_len but leaves
 * wdev->connected true until cfg80211_disconnected() runs.
 */
static bool wdev_has_bss;
static size_t wdev_ssid_len;

static void cfg80211_connect_done(struct net_device *d,
				  struct cfg80211_connect_resp_params *p, int g)
{
	(void)d; (void)g;
	connect_reports++;
	if (p->links[0].bssid)
		memcpy(last_connect_bssid, p->links[0].bssid, ETH_ALEN);
	else
		memset(last_connect_bssid, 0, ETH_ALEN);
	wdev_has_bss = false;
	if (p->status == WLAN_STATUS_SUCCESS) {
		connect_succeeded++;
		vif.wdev.connected = true;
		wdev_has_bss = true;
		wdev_ssid_len = vif.profile.ssid_len;
	} else {
		connect_failed++;
		wdev_ssid_len = 0;
	}
}

static void cfg80211_disconnected(struct net_device *d, u16 reason,
				  const u8 *ie, size_t ie_len,
				  bool local, int g)
{
	(void)d; (void)ie; (void)ie_len; (void)local; (void)g;
	disconnect_reports++;
	last_disconnect_reason = reason;
	vif.wdev.connected = false;
	wdev_has_bss = false;
	wdev_ssid_len = 0;
}
"""

MAIN = r"""
static const u8 AP1[ETH_ALEN] = { 0xaa, 0x11, 0x22, 0x33, 0x44, 0x01 };
static const u8 AP2[ETH_ALEN] = { 0xbb, 0x11, 0x22, 0x33, 0x44, 0x02 };

static void setup_connected(void)
{
	memset(&wiphy, 0, sizeof(wiphy));
	memset(&bus, 0, sizeof(bus));
	memset(&pub, 0, sizeof(pub));
	memset(&cfg, 0, sizeof(cfg));
	memset(&vif, 0, sizeof(vif));
	memset(&ifp, 0, sizeof(ifp));
	memset(&ndev, 0, sizeof(ndev));

	bus.state = BRCMF_BUS_UP;
	pub.bus_if = &bus;
	pub.config = &cfg;
	pub.join_param_handler.version = 1;
	pub.join_param_handler.get_struct_for_connect = stub_get_join;
	pub.join_param_handler.get_join_from_ext_join = stub_get_fallback;

	cfg.pub = &pub;
	cfg.wiphy = &wiphy;
	cfg.p2p.bss_idx[0].vif = &vif;

	vif.wdev.iftype = NL80211_IFTYPE_STATION;
	vif.wdev.wiphy = &wiphy;
	vif.wdev.netdev = &ndev;
	vif.wdev.connected = true;
	vif.ifp = &ifp;
	set_bit(BRCMF_VIF_STATUS_READY, &vif.sme_state);
	set_bit(BRCMF_VIF_STATUS_CONNECTED, &vif.sme_state);
	set_bit(BRCMF_VIF_STATUS_FW_LINK, &vif.sme_state);

	memcpy(vif.profile.bssid, AP1, ETH_ALEN);
	memcpy(vif.profile.ssid, "HomeWiFi", 8);
	vif.profile.ssid_len = 8;
	vif.profile.use_fwsup = BRCMF_PROFILE_FWSUP_PSK;
	vif.profile.is_ft = true;

	ifp.drvr = &pub;
	ifp.vif = &vif;
	ifp.ndev = &ndev;
	ndev.ifp = &ifp;
	ndev.carrier = true;

	wdev_has_bss = true;
	wdev_ssid_len = 8;

	connect_reports = connect_failed = connect_succeeded = 0;
	disconnect_reports = disassoc_cmds = pmk_clears = 0;
	roam_done_calls = watchdog_queues = 0;
	bss_known = true;
	wpa_ver_err = key_mgmt_err = join_iovar_err = set_ssid_err = 0;
	last_disconnect_reason = 0;
	memset(last_connect_bssid, 0, sizeof(last_connect_bssid));
}

static void start_reassoc(void)
{
	struct cfg80211_connect_params p = {
		.bssid = AP2,
		.ssid = (const u8 *)"HomeWiFi",
		.ssid_len = 8,
	};

	assert(brcmf_cfg80211_connect(&wiphy, &ndev, &p) == 0);
	assert(test_bit(BRCMF_VIF_STATUS_CONNECTED, &vif.sme_state));
	assert(test_bit(BRCMF_VIF_STATUS_CONNECTING, &vif.sme_state));
	assert(!memcmp(vif.profile.bssid, AP2, ETH_ALEN));
}

int main(void)
{
	int controls = 0;

	/* 1. Reassociation fails with BRCMF_E_SET_SSID NO_NETWORKS/TIMEOUT/FAIL. */
	u32 statuses[] = { BRCMF_E_STATUS_NO_NETWORKS, BRCMF_E_STATUS_TIMEOUT,
			   BRCMF_E_STATUS_FAIL };
	for (size_t i = 0; i < sizeof(statuses) / sizeof(statuses[0]); i++) {
		setup_connected();
		start_reassoc();
		struct brcmf_event_msg e = {
			.event_code = BRCMF_E_SET_SSID,
			.status = statuses[i],
		};
		memcpy(e.addr, AP2, ETH_ALEN);
		assert(brcmf_notify_connect_status(&ifp, &e, NULL) == 0);
		assert(connect_failed == 1);
		assert(!memcmp(last_connect_bssid, AP2, ETH_ALEN));
		assert(disconnect_reports == 1);
		assert(last_disconnect_reason == WLAN_REASON_UNSPECIFIED);
		assert(!vif.wdev.connected);
		assert(!test_bit(BRCMF_VIF_STATUS_CONNECTED, &vif.sme_state));
		assert(!test_bit(BRCMF_VIF_STATUS_CONNECTING, &vif.sme_state));
		assert(!ndev.carrier);
		assert(is_zero_ether_addr(vif.profile.bssid));
		controls++;
	}

	/* 2. Reassociation fails with BRCMF_E_PSK_SUP failure. */
	{
		setup_connected();
		start_reassoc();
		struct brcmf_event_msg e = {
			.event_code = BRCMF_E_PSK_SUP,
			.status = BRCMF_E_STATUS_FAIL,
		};
		assert(brcmf_notify_connect_status(&ifp, &e, NULL) == 0);
		assert(connect_failed == 1 && disconnect_reports == 1);
		assert(!vif.wdev.connected && !ndev.carrier);
		assert(!test_bit(BRCMF_VIF_STATUS_CONNECTED, &vif.sme_state));
		assert(is_zero_ether_addr(vif.profile.bssid));
		controls++;
	}

	/* 3. Reassociation fails with BRCMF_E_LINK + NO_NETWORKS. */
	{
		setup_connected();
		start_reassoc();
		struct brcmf_event_msg e = {
			.event_code = BRCMF_E_LINK,
			.flags = BRCMF_EVENT_MSG_LINK,
			.status = BRCMF_E_STATUS_NO_NETWORKS,
		};
		assert(brcmf_notify_connect_status(&ifp, &e, NULL) == 0);
		assert(connect_failed == 1 && disconnect_reports == 1);
		assert(!vif.wdev.connected && !ndev.carrier);
		assert(!test_bit(BRCMF_VIF_STATUS_CONNECTED, &vif.sme_state));
		controls++;
	}

	/* 4. Stray BRCMF_E_PSK_SUP failure while connected (not joining) keeps link up. */
	{
		setup_connected();
		struct brcmf_event_msg e = {
			.event_code = BRCMF_E_PSK_SUP,
			.status = BRCMF_E_STATUS_FAIL,
		};
		assert(brcmf_notify_connect_status(&ifp, &e, NULL) == 0);
		assert(connect_reports == 0 && disconnect_reports == 0);
		assert(vif.wdev.connected && ndev.carrier);
		assert(test_bit(BRCMF_VIF_STATUS_CONNECTED, &vif.sme_state));
		assert(!memcmp(vif.profile.bssid, AP1, ETH_ALEN));
		controls++;
	}

	/* 5. Normal (unconnected) join failure does not send spurious disconnect. */
	{
		setup_connected();
		clear_bit(BRCMF_VIF_STATUS_CONNECTED, &vif.sme_state);
		vif.wdev.connected = false;
		ndev.carrier = false;
		struct cfg80211_connect_params p = {
			.bssid = AP2,
			.ssid = (const u8 *)"HomeWiFi",
			.ssid_len = 8,
		};
		assert(brcmf_cfg80211_connect(&wiphy, &ndev, &p) == 0);
		struct brcmf_event_msg e = {
			.event_code = BRCMF_E_SET_SSID,
			.status = BRCMF_E_STATUS_TIMEOUT,
		};
		assert(brcmf_notify_connect_status(&ifp, &e, NULL) == 0);
		assert(connect_failed == 1 && disconnect_reports == 0);
		assert(!ndev.carrier);
		controls++;
	}

	/* 6. Normal join link-up with unknown BSS must NOT raise carrier. */
	{
		setup_connected();
		clear_bit(BRCMF_VIF_STATUS_CONNECTED, &vif.sme_state);
		vif.wdev.connected = false;
		ndev.carrier = false;
		set_bit(BRCMF_VIF_STATUS_CONNECTING, &vif.sme_state);
		vif.profile.use_fwsup = BRCMF_PROFILE_FWSUP_NONE;
		bss_known = false;
		struct brcmf_event_msg e = {
			.event_code = BRCMF_E_SET_SSID,
			.status = BRCMF_E_STATUS_SUCCESS,
		};
		memcpy(e.addr, AP2, ETH_ALEN);
		assert(brcmf_notify_connect_status(&ifp, &e, NULL) == 0);
		assert(connect_failed == 1 && disconnect_reports == 0);
		assert(!ndev.carrier);
		assert(!test_bit(BRCMF_VIF_STATUS_CONNECTED, &vif.sme_state));
		controls++;
	}

	/* 7. Roam event on unconnected join with unknown BSS must NOT raise carrier. */
	{
		setup_connected();
		clear_bit(BRCMF_VIF_STATUS_CONNECTED, &vif.sme_state);
		vif.wdev.connected = false;
		ndev.carrier = false;
		set_bit(BRCMF_VIF_STATUS_CONNECTING, &vif.sme_state);
		bss_known = false;
		struct brcmf_event_msg e = {
			.event_code = BRCMF_E_ROAM,
			.status = BRCMF_E_STATUS_SUCCESS,
		};
		memcpy(e.addr, AP2, ETH_ALEN);
		assert(brcmf_notify_roaming_status(&ifp, &e, NULL) == 0);
		assert(connect_failed == 1 && !ndev.carrier);
		controls++;
	}

	/* 8. Reassociation link-up with unknown BSS tears down old link cleanly. */
	{
		setup_connected();
		start_reassoc();
		bss_known = false;
		struct brcmf_event_msg e = {
			.event_code = BRCMF_E_SET_SSID,
			.status = BRCMF_E_STATUS_SUCCESS,
		};
		memcpy(e.addr, AP2, ETH_ALEN);
		assert(brcmf_notify_connect_status(&ifp, &e, NULL) == 0);
		assert(connect_failed == 1 && disconnect_reports == 1);
		assert(!vif.wdev.connected && !ndev.carrier);
		assert(!test_bit(BRCMF_VIF_STATUS_CONNECTED, &vif.sme_state));
		assert(is_zero_ether_addr(vif.profile.bssid));
		controls++;
	}

	/* 9. Synchronous connect() error while connected restores profile so AP1 link-down works. */
	for (int mode = 0; mode < 3; mode++) {
		setup_connected();
		if (mode == 0)
			wpa_ver_err = -EOPNOTSUPP;
		else if (mode == 1)
			key_mgmt_err = -EINVAL;
		else {
			join_iovar_err = -EBADE;
			set_ssid_err = -EIO;
		}
		struct cfg80211_connect_params p = {
			.bssid = AP2,
			.ssid = (const u8 *)"HomeWiFi",
			.ssid_len = 8,
		};
		assert(brcmf_cfg80211_connect(&wiphy, &ndev, &p) < 0);
		assert(test_bit(BRCMF_VIF_STATUS_CONNECTED, &vif.sme_state));
		assert(!test_bit(BRCMF_VIF_STATUS_CONNECTING, &vif.sme_state));
		assert(!memcmp(vif.profile.bssid, AP1, ETH_ALEN));
		assert(vif.profile.use_fwsup == BRCMF_PROFILE_FWSUP_PSK);
		assert(vif.profile.is_ft);
		/* Subsequent link-down from AP1 must match profile->bssid and disconnect. */
		struct brcmf_event_msg ld = {
			.event_code = BRCMF_E_DEAUTH_IND,
			.reason = 3,
		};
		memcpy(ld.addr, AP1, ETH_ALEN);
		assert(brcmf_notify_connect_status(&ifp, &ld, NULL) == 0);
		assert(disconnect_reports == 1 && !vif.wdev.connected && !ndev.carrier);
		assert(!test_bit(BRCMF_VIF_STATUS_CONNECTED, &vif.sme_state));
		controls++;
	}

	printf("%d reassociation failure controls passed\n", controls);
	return 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path)
    parser.add_argument('--cfg', type=Path, default=DRIVER / 'cfg80211.c')
    parser.add_argument('--mutation', choices=[
        'skip-nonetwork-teardown',
        'skip-bss-missing-ret',
        'skip-bss-missing-teardown',
        'skip-connect-restore',
    ])
    args = parser.parse_args()

    source = args.cfg.read_text()
    fns = [
        'brcmf_init_prof',
        'brcmf_map_fw_linkdown_reason',
        'brcmf_link_down',
        'brcmf_connect_set_target',
        'brcmf_mark_old_link',
        'brcmf_is_old_link_event',
        'brcmf_cfg80211_connect',
        'brcmf_fwsup_runs_psk',
        'brcmf_fwsup_link_up',
        'brcmf_fwsup_roam_keyed',
        'brcmf_is_linkup',
        'brcmf_is_linkdown',
        'brcmf_is_nonetwork',
        'brcmf_bss_known',
        'brcmf_fwsup_is_authorized',
        'brcmf_bss_connect_done',
        'brcmf_notify_connect_status',
        'brcmf_notify_roaming_status',
    ]
    body = ''.join(function(source, name) for name in fns)
    original = body
    if args.mutation == 'skip-nonetwork-teardown':
        body = body.replace(
            '} else if (!brcmf_bss_connect_done(cfg, ndev, e, false) &&\n'
            '\t\t\t   test_bit(BRCMF_VIF_STATUS_CONNECTED,\n'
            '\t\t\t\t    &ifp->vif->sme_state)) {',
            '} else if (!brcmf_bss_connect_done(cfg, ndev, e, false) && false) {', 1)
    elif args.mutation == 'skip-bss-missing-ret':
        body = body.replace('return bss_missing ? -ENOENT : 0;', '(void)bss_missing; return 0;', 1)
    elif args.mutation == 'skip-bss-missing-teardown':
        body = body.replace('} else if (conn_ret == -ENOENT &&', '} else if (false && conn_ret == -ENOENT &&', 1)
    elif args.mutation == 'skip-connect-restore':
        body = body.replace('if (was_connected &&\n\t\t    test_bit(BRCMF_VIF_STATUS_CONNECTED,',
                            'if (false && was_connected &&\n\t\t    test_bit(BRCMF_VIF_STATUS_CONNECTED,', 1)
    if args.mutation and body == original:
        raise ValueError(f'Mutation {args.mutation} had no effect')

    code = PREFIX.replace('/* WEDGE_ENUM */', wedge_kind(args.cfg.parent)) + body + MAIN

    def run(out):
        out.mkdir(parents=True, exist_ok=True)
        src = out / 'reassoc-fail.c'
        src.write_text(code)
        exe = out / 'reassoc-fail'
        subprocess.run(['cc', '-std=gnu11', '-O1', '-g', '-Wall', '-Wextra', '-Werror',
                        '-Wno-unused-function', '-Wno-unused-parameter', '-Wno-sign-compare',
                        '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
                        str(src), '-o', str(exe)], check=True)
        result = subprocess.run([str(exe)], capture_output=True, text=True)
        receipt = {'exit': result.returncode, 'stdout': result.stdout, 'stderr': result.stderr,
                   'mutation': args.mutation}
        (out / 'results.json').write_text(json.dumps(receipt, indent=2) + '\n')
        sys.stdout.write(result.stdout or result.stderr)
        return result.returncode != 0

    if args.out:
        return run(args.out)
    with tempfile.TemporaryDirectory(prefix='brcmf-reassoc-fail-') as out:
        return run(Path(out))


if __name__ == '__main__':
    raise SystemExit(main())
