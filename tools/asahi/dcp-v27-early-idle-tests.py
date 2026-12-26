#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Run the RTKit idle and the undo of dcp_v27_early_suspend() against a mock firmware.

The firmware takes the AP's idle, then may refuse or never answer its own. A
second AP idle while the AP is already idle crashes it ("Invalid AP power").
The driver must ask once, put the AP back on and send the undo calls to a
firmware that still lives.
"""

from __future__ import annotations

import argparse
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "drivers/gpu/drm/apple/dcp-v27-sleep.c"

MUTATIONS: dict[str, tuple[str, str]] = {
    "retry-on-refusal": (
        "\tret = apple_rtkit_idle(dcp->rtk);\n",
        "\tret = apple_rtkit_idle(dcp->rtk);\n"
        "\tif (ret)\n"
        "\t\tret = apple_rtkit_idle(dcp->rtk);\n",
    ),
    "skip-ap-on": (
        "\t\tif (apple_rtkit_ap_power(dcp->rtk, true))\n",
        "\t\tif (0)\n",
    ),
}

HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdio.h>

#define APPLE_RTKIT_IDLE_RETAINED 1
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define dev_info(...) ((void)0)
#define dev_warn(...) ((void)0)
#define dev_err(...) ((void)0)
#define msleep(...) ((void)0)
#define msecs_to_jiffies(ms) (ms)

enum { DCP_V27_TX_PANEL_OPEN, DCP_V27_TX_REPLIES };
struct apple_rtkit { bool ap_idle, crashed; int idles, answer; };
struct device { int unused; };
struct dcp_v27_early { const char *steps; bool stopped; };
struct apple_dcp {
	struct device *dev;
	struct apple_rtkit *rtk;
	int sleep_v27_closed;
	bool crashed, v27_keep_mode, v27_dpms_was_soft_off, pipe_enabled_h17p;
};

static int stops, restarts, undos, reopens, armed;

/* As apple_rtkit_idle(): the AP's idle first, then the firmware's own. */
static int apple_rtkit_idle(struct apple_rtkit *rtk)
{
	rtk->idles++;
	if (rtk->crashed)
		return -EINVAL;
	if (rtk->ap_idle) {
		rtk->crashed = true;
		return -ETIME;
	}
	rtk->ap_idle = true;
	return rtk->answer;
}

static int apple_rtkit_ap_power(struct apple_rtkit *rtk, bool on)
{
	if (rtk->crashed)
		return -EINVAL;
	rtk->ap_idle = !on;
	return 0;
}

#define apple_rtkit_poll(rtk) ((void)0)
#define apple_rtkit_wake(rtk) 0
#define dcp_v27_early_services_flush(dcp) ((void)0)
#define dcp_v27_early_step(e, name, result) (result)
#define dcp_v27_early_stop(dcp, e) (stops++, (e)->stopped = true, 0)
#define dcp_v27_early_restart(dcp, e) ((void)restarts++)
#define device_set_wakeup_path(dev) ((void)armed++)
#define iomfb_queue_settle(dcp, t) 0
#define iomfb_v27_wake_present(dcp) ((void)0)
#define dcp_v27_early_reopen(dcp, e) ((void)reopens++)
#define dcp_s2r_put_darts(dcp) ((void)0)

/* The endpoints answer only a live firmware with the AP on. */
static int dcp_v27_early_calls_on(struct apple_dcp *dcp, struct dcp_v27_early *e, bool cycle)
{
	undos++;
	return dcp->rtk->crashed || dcp->rtk->ap_idle ? -ETIMEDOUT : 0;
}

static int suspend_from_idle(struct apple_dcp *dcp, struct dcp_v27_early *e)
{
	int ret;

@BODY@

static void refused(int answer)
{
	struct device dev = { 0 };
	struct apple_rtkit rtk = { .answer = answer };
	struct apple_dcp dcp = { .dev = &dev, .rtk = &rtk };
	struct dcp_v27_early e = { .steps = "" };

	stops = restarts = undos = reopens = armed = 0;
	assert(suspend_from_idle(&dcp, &e) == -EBUSY);
	assert(rtk.idles == 1);
	assert(!rtk.crashed && !rtk.ap_idle);
	assert(undos == 1 && reopens == 1);
	assert(!dcp.crashed);
	assert(!stops && !restarts && !armed);
}

int main(void)
{
	struct device dev = { 0 };
	struct apple_rtkit rtk = { 0 };
	struct apple_dcp dcp = { .dev = &dev, .rtk = &rtk };
	struct dcp_v27_early e = { .steps = "" };

	assert(suspend_from_idle(&dcp, &e) == 0);
	assert(rtk.idles == 1 && stops == 1 && armed == 1 && !undos);

	refused(-ETIME);
	refused(APPLE_RTKIT_IDLE_RETAINED);
	puts("PASS dcp_v27_early_idle: asked once; a refused idle leaves the firmware alive");
	return 0;
}
"""


def body(mutation: str | None) -> str:
    source = SOURCE.read_text()
    start = source.index("\nint dcp_v27_early_suspend(struct apple_dcp *dcp)\n{")
    text = source[start:source.index("\n}\n", start) + 3]
    text = text[text.index("\tret = apple_rtkit_idle(dcp->rtk);\n"):]
    if mutation:
        old, new = MUTATIONS[mutation]
        if text.count(old) != 1:
            raise SystemExit(f"mutation {mutation}: pattern found {text.count(old)} times")
        text = text.replace(old, new)
    return text


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mutation", choices=sorted(MUTATIONS))
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="dcp-v27-early-idle-") as tmp:
        code = Path(tmp) / "test.c"
        code.write_text(HARNESS.replace("@BODY@", body(args.mutation)))
        binary = Path(tmp) / "test"
        subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                        "-Wno-unused-parameter", "-Wno-unused-label",
                        "-Wno-unused-function",
                        "-o", str(binary), str(code)], check=True)
        raise SystemExit(subprocess.run([str(binary)], check=False).returncode)


if __name__ == "__main__":
    main()
