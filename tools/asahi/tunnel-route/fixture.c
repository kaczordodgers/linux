/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define BIT(n) (1U << (n))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define lockdep_assert_held(x) ((void)0)
#define list_for_each_entry(r, head, link) \
	for ((r) = *(head); (r); (r) = (r)->next)
/* CORE_HEADER */
struct mux_chip;
struct mux_control {
	struct mux_chip *chip;
};
/* Up to the DP-alt output and four DP IN outputs (the T8142 layout). */
struct mux_chip {
	struct mux_control mux[1 + DCP_FABRIC_DPIN_MAX];
	unsigned int controllers;
};
struct apple_connector {
	u32 candidate_crtcs;
};
struct apple_crtc {
	struct {
		unsigned int index;
	} base;
};
struct device {
	int unused;
};
struct platform_device {
	struct device dev;
};
static struct platform_device *to_platform_device(struct device *dev)
{
	return (struct platform_device *)dev;
}
struct apple_dcp {
	struct dcp_fabric_pipeline fabric;
	struct device *dev;
	struct apple_crtc *crtc;
	bool tb_retiring, external, clamshell, clamshell_free;
	bool typec_cable_connected;
	void *typec_connector;
	void *fixed_phy, *active_typec_route;
};
struct apple_dcp_typec_route {
	struct apple_dcp_typec_route *next;
	struct apple_dcp *dcp;
	struct dcp_fabric_route core;
	bool tunnel;
	unsigned int tunnel_dpin, mux_index;
	struct mux_control *xbar, *dpin[DCP_FABRIC_DPIN_MAX];
};
struct apple_dcp_typec_port {
	struct dcp_fabric_port core;
	struct dcp_fabric_plan plan;
	struct apple_dcp_typec_route *routes, *preferred_route;
	/* The owner slots, laid out as in production (one per DP IN with fixed CRTCs). */
	union {
		struct {
			struct apple_dcp_typec_route *owner, *secondary_owner;
			struct apple_dcp_typec_route *dpin_owner[2];
		};
		struct apple_dcp_typec_route *slots[DCP_FABRIC_DPIN_MAX];
	};
	struct apple_connector *connector, *secondary_connector;
	bool dp_wanted, dp_hpd, hpd, typec_yielded;
};
static bool t6030, t8132_ext, t8132_m4, ext_failed;
static unsigned int connect_oob_calls, reconnect_calls;
static unsigned long last_reconnect_delay;
static int dcp_dptx_connect_oob(struct platform_device *pdev, u32 port)
{
	(void)pdev;
	assert(port == 0);
	connect_oob_calls++;
	return 0;
}
static void __attribute__((unused))
dcp_queue_typec_reconnect(struct apple_dcp *dcp, unsigned long delay)
{
	(void)dcp;
	reconnect_calls++;
	last_reconnect_delay = delay;
}
/* Production: the T6030 display crossbar block is in the device tree. */
static bool dcp_fabric_t6030_xbar(void)
{
	return t6030;
}
/* Production: an M4-adopted apple,t8132-dcpext (dcp_t8132_ext_m4_node()). */
static bool __attribute__((unused)) dcp_is_t8132_ext(const struct apple_dcp *dcp)
{
	return t8132_ext && t8132_m4;
}
/* Production: any apple,t8132-dcpext, on the M4 backend or firmware 27. */
static bool __attribute__((unused)) dcp_t8132_ext_hw(const struct apple_dcp *dcp)
{
	return t8132_ext;
}
#define drm_crtc_index(crtc) ((crtc)->index)
static bool dcp_typec_route_busy(struct apple_dcp_typec_route *r)
{
	return false;
}
static bool dcp_typec_tunnel_held(struct apple_dcp *d)
{
	return false;
}
static bool dcp_typec_safe_held(struct apple_dcp *d)
{
	return false;
}
static enum dcp_fabric_presence_state dcp_hdmi_presence(struct apple_dcp *d)
{
	return DCP_FABRIC_ABSENT;
}
static bool dcp_tb_services_ready(struct apple_dcp *d)
{
	return true;
}
static bool iomfb_m4_ext_failed(struct apple_dcp *d)
{
	return ext_failed;
}

/* No pipeline here helps another one's display. */
static bool dcp_peer_lent_v27(struct apple_dcp *d, bool *active)
{
	*active = false;
	return false;
}
/* PRODUCTION_FUNCTIONS */
int main(void)
{
	struct mux_chip chip = { .controllers = 3 };
	struct apple_crtc crtc = { .base.index = 1 };
	struct apple_dcp dcp = { .crtc = &crtc };
	struct apple_dcp_typec_route source0 = { .dcp = &dcp,
						 .xbar = &chip.mux[0] };
	struct apple_dcp_typec_route source2 = {
		.dcp = &dcp,
		.xbar = &chip.mux[0],
		.mux_index = 2,
	};
	struct apple_dcp_typec_port port = { .routes = &source0 };
	source0.next = &source2;
	for (unsigned int i = 0; i < 1 + DCP_FABRIC_DPIN_MAX; i++)
		chip.mux[i].chip = &chip;
	for (unsigned int soc = 0; soc < 2; soc++) {
		t6030 = soc;
		for (unsigned int named = 0; named < 2; named++) {
			source0.dpin[0] = source2.dpin[0] =
				named ? &chip.mux[1] : NULL;
			source0.dpin[1] = source2.dpin[1] =
				named ? &chip.mux[2] : NULL;
			dcp_fabric_snapshot_port(&port, true);
			assert(port.core.routes == &source0.core);
			assert(source0.core.next == &source2.core);
			assert(!source2.core.next);
			assert(source0.core.tunnel_clock_blocked == 0);
			assert(source2.core.tunnel_clock_blocked == 0);
			assert(dcp_typec_tunnel_ctl(&source0, 0) ==
			       &chip.mux[1]);
			assert(dcp_typec_tunnel_ctl(&source0, 1) ==
			       &chip.mux[2]);
			assert(dcp_typec_tunnel_ctl(&source2, 0) ==
			       &chip.mux[1]);
			assert(dcp_typec_tunnel_ctl(&source2, 1) ==
			       &chip.mux[2]);
			/* A three-output crossbar has no DP IN 2/3 output. */
			assert(!dcp_typec_tunnel_ctl(&source0, 2));
			assert(!dcp_typec_tunnel_ctl(&source0, 3));
			assert(!dcp_typec_tunnel_ctl(&source0, DCP_FABRIC_DPIN_MAX));
			/* Late migration checks the real route, even with a stale snapshot. */
			source2.core.tunnel_clock_blocked = 0;
			assert(dcp_typec_tunnel_ctl(&source2, 0) ==
			       &chip.mux[1]);
		}
	}
	/* T6030 has no display-engine clock for a tunnel on source 1. */
	struct apple_dcp_typec_route source1 = {
		.dcp = &dcp,
		.xbar = &chip.mux[0],
		.mux_index = 1,
	};
	for (unsigned int soc = 0; soc < 2; soc++) {
		t6030 = soc;
		for (unsigned int dpin = 0; dpin < 2; dpin++)
			assert(dcp_typec_tunnel_ctl(&source1, dpin) ==
			       (soc ? NULL : &chip.mux[1 + dpin]));
	}
	/*
	 * A T8132 dcpext is a tunnel clock source as crossbar source 2 or 4,
	 * on either DP IN, never as 0, 1 or 3, whatever the machine, and
	 * whatever backend drives it: the M4 one or firmware 27 (27.2).
	 */
	t8132_ext = true;
	for (unsigned int soc = 0; soc < 4; soc++) {
		t6030 = soc & 1;
		t8132_m4 = soc & 2;
		for (unsigned int source = 0; source < 5; source++) {
			struct apple_dcp_typec_route r = {
				.dcp = &dcp,
				.xbar = &chip.mux[0],
				.mux_index = source,
			};
			struct apple_dcp_typec_port p = { .routes = &r };
			bool ok = source == 2 || source == 4;

			dcp_fabric_snapshot_port(&p, true);
			assert(p.core.routes == &r.core);
			assert(r.core.tunnel_clock_blocked == (ok ? 0 : 3));
			for (unsigned int dpin = 0; dpin < 2; dpin++)
				assert(dcp_typec_tunnel_ctl(&r, dpin) ==
				       (ok ? &chip.mux[1 + dpin] : NULL));
			assert(!dcp_typec_tunnel_ctl(&r, 2) && !dcp_typec_tunnel_ctl(&r, 3));
		}
	}
	t8132_ext = false;
	t8132_m4 = false;
	/*
	 * T6050: a T8142-layout crossbar has an output per DP IN, named or by
	 * the legacy order; a four-output one has no DP IN 3.
	 */
	t6030 = false;
	for (unsigned int outputs = 4; outputs <= 1 + DCP_FABRIC_DPIN_MAX; outputs++) {
		struct mux_chip xbar = { .controllers = outputs };
		struct apple_dcp_typec_route r = { .dcp = &dcp, .xbar = &xbar.mux[0] };

		for (unsigned int i = 0; i < 1 + DCP_FABRIC_DPIN_MAX; i++)
			xbar.mux[i].chip = &xbar;
		for (unsigned int named = 0; named < 2; named++) {
			for (unsigned int dpin = 0; dpin < DCP_FABRIC_DPIN_MAX; dpin++)
				r.dpin[dpin] = named && dpin + 1 < outputs ?
					&xbar.mux[1 + dpin] : NULL;
			for (unsigned int dpin = 0; dpin < DCP_FABRIC_DPIN_MAX; dpin++)
				assert(dcp_typec_tunnel_ctl(&r, dpin) ==
				       (dpin + 1 < outputs ? &xbar.mux[1 + dpin] : NULL));
			assert(!dcp_typec_tunnel_ctl(&r, DCP_FABRIC_DPIN_MAX));
		}
	}
	/* A direct stream does not take a pipeline whose session failed. */
	dcp_fabric_snapshot_port(&port, false);
	assert(dcp.fabric.services_ready);
	ext_failed = true;
	dcp_fabric_snapshot_port(&port, false);
	assert(!dcp.fabric.services_ready);
	ext_failed = false;
	/* The snapshot carries every owner slot, DP IN 2 and 3's own included. */
	for (unsigned int slot = 0; slot < DCP_FABRIC_DPIN_MAX; slot++) {
		memset(port.slots, 0, sizeof(port.slots));
		port.slots[slot] = &source2;
		dcp_fabric_snapshot_port(&port, true);
		for (unsigned int i = 0; i < DCP_FABRIC_DPIN_MAX; i++)
			assert(port.core.owner[i] == (i == slot ? &source2.core : NULL));
	}
	memset(port.slots, 0, sizeof(port.slots));
	/* A display that yielded both pipes to an HDMI display wants none. */
	for (unsigned int yielded = 0; yielded < 2; yielded++) {
		port.dp_wanted = true;
		port.typec_yielded = yielded;
		dcp_fabric_snapshot_port(&port, true);
		assert(port.core.wanted == !yielded);
	}
	/*
	 * Replaying HPD on takeover/rebalance must queue reconnect on M4 26.6.2
	 * external pipelines (dcp_is_t8132_ext, where typec_connector is NULL),
	 * matching dcp_typec_route_apply().
	 */
	{
		struct platform_device pdev = { 0 };
		int dummy_connector = 0;

		dcp.dev = &pdev.dev;
		port.owner = &source0;

		/* No HPD: nothing connected or queued. */
		connect_oob_calls = reconnect_calls = 0;
		dcp.typec_cable_connected = false;
		dcp.typec_connector = NULL;
		t8132_ext = true;
		t8132_m4 = true;
		port.dp_hpd = false;
		dcp_typec_port_attach(&port);
		assert(!port.hpd && !dcp.typec_cable_connected);
		assert(connect_oob_calls == 0 && reconnect_calls == 0);

		/* M4 26.6.2 dcpext (typec_connector == NULL): queues reconnect(0). */
		connect_oob_calls = reconnect_calls = 0;
		last_reconnect_delay = 99;
		dcp.typec_cable_connected = false;
		port.dp_hpd = true;
		dcp_typec_port_attach(&port);
		assert(port.hpd && dcp.typec_cable_connected);
		assert(connect_oob_calls == 0 && reconnect_calls == 1 &&
		       last_reconnect_delay == 0);

		/* Firmware 27.2 / classic pipeline with typec_connector: OOB connect. */
		connect_oob_calls = reconnect_calls = 0;
		dcp.typec_cable_connected = false;
		dcp.typec_connector = &dummy_connector;
		t8132_m4 = false;
		dcp_typec_port_attach(&port);
		assert(port.hpd && dcp.typec_cable_connected);
		assert(connect_oob_calls == 1 && reconnect_calls == 0);

		/* Unregistered non-M4 pipeline without connector: neither called. */
		connect_oob_calls = reconnect_calls = 0;
		dcp.typec_cable_connected = false;
		dcp.typec_connector = NULL;
		t8132_ext = false;
		t8132_m4 = false;
		dcp_typec_port_attach(&port);
		assert(port.hpd && dcp.typec_cable_connected);
		assert(connect_oob_calls == 0 && reconnect_calls == 0);

		port.owner = NULL;
	}
	puts("PASS: DCP snapshot, named/legacy controls, invalid DP IN, stale snapshot, T8132 dcpext sources, T6050 four DP INs, owner slots, yielded port, port attach");
	return 0;
}
