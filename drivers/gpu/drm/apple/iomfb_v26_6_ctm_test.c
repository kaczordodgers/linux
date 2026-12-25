// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * The colour matrix ahead of a swap, included at the end of iomfb_v26_6.c so
 * that the production dcp_v26_swap() runs against a stubbed RPC stream.
 */
#include <kunit/device.h>
#include <kunit/test.h>

#define V26_CTM_MAX_CALLS 16

struct v26_ctm {
	struct apple_dcp_v26 v26;
	u32 tags[V26_CTM_MAX_CALLS];
	unsigned int calls;
	u32 set_status, get_status;
	/* The call that is lost, if any. */
	u32 lost;
	/* What the setter last programmed: the panel's red coefficient. */
	u64 panel_red;
};

static int v26_ctm_call(struct apple_dcp_v26 *v26, u32 tag, const void *in, u32 in_size,
			void *out, u32 out_size, u32 completion)
{
	struct v26_ctm *s = container_of(v26, struct v26_ctm, v26);

	if (v26->failed)
		return -EIO;
	if (s->calls < V26_CTM_MAX_CALLS)
		s->tags[s->calls] = tag;
	s->calls++;
	memset(out, 0, out_size);
	if (tag == s->lost) {
		v26->failed = true;
		return -ETIMEDOUT;
	}
	switch (tag) {
	case A(423):
		put_unaligned_le32(s->set_status, out);
		if (!s->set_status)
			s->panel_red = get_unaligned_le64((const u8 *)in + 4);
		break;
	case A(422):
		put_unaligned_le64(s->panel_red, out);
		put_unaligned_le32(s->get_status, (u8 *)out + 72);
		break;
	case A(406):
		/* The swap id. */
		put_unaligned_le32(1, out);
		break;
	}
	return 0;
}

static struct v26_ctm *v26_ctm_setup(struct kunit *test)
{
	struct v26_ctm *s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	struct device *dev = kunit_device_register(test, "dcp-v26-ctm");

	KUNIT_ASSERT_NOT_NULL(test, s);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	s->v26.dev = dev;
	mutex_init(&s->v26.lock);
	s->v26.link.dev = dev;
	mutex_init(&s->v26.link.lock);
	init_waitqueue_head(&s->v26.link.wait);
	INIT_LIST_HEAD(&s->v26.link.events);
	init_completion(&s->v26.link.ready);
	s->panel_red = 1ULL << 32;
	kunit_activate_static_stub(test, dcp_v26_call, v26_ctm_call);
	return s;
}

/* A black frame; with @change, its commit sets the red coefficient to @red. */
static int v26_ctm_frame(struct v26_ctm *s, bool change, u64 red)
{
	struct drm_color_ctm ctm = { .matrix = { red, 0, 0, 0, 1ULL << 32, 0, 0, 0, 1ULL << 32 } };
	struct drm_property_blob blob = { .data = &ctm, .length = sizeof(ctm) };
	struct drm_crtc_state state = { .color_mgmt_changed = change, .ctm = &blob };
	ktime_t completed;

	s->calls = 0;
	return dcp_v26_swap(&s->v26, NULL, 0, 0, 0, 0, &completed, &state);
}

/* The setter refuses: the old matrix stays, the frame is shown, the next change is sent. */
static void v26_ctm_setter_refused(struct kunit *test)
{
	struct v26_ctm *s = v26_ctm_setup(test);

	s->set_status = 1;
	KUNIT_EXPECT_EQ(test, v26_ctm_frame(s, true, 1ULL << 31), 0);
	KUNIT_ASSERT_FALSE(test, s->v26.failed);
	KUNIT_EXPECT_FALSE(test, s->v26.link.failed);
	KUNIT_ASSERT_EQ(test, s->calls, 3U);
	KUNIT_EXPECT_EQ(test, s->tags[0], A(423));
	KUNIT_EXPECT_EQ(test, s->tags[1], A(406));
	KUNIT_EXPECT_EQ(test, s->tags[2], A(407));
	KUNIT_EXPECT_EQ(test, s->panel_red, 1ULL << 32);

	/* Not asked again by a frame that changes no colour. */
	KUNIT_EXPECT_EQ(test, v26_ctm_frame(s, false, 1ULL << 31), 0);
	KUNIT_EXPECT_EQ(test, s->calls, 2U);

	s->set_status = 0;
	KUNIT_EXPECT_EQ(test, v26_ctm_frame(s, true, 1ULL << 30), 0);
	KUNIT_EXPECT_EQ(test, s->calls, 4U);
	KUNIT_EXPECT_EQ(test, s->panel_red, 1ULL << 30);
}

/* The readback refuses: the matrix is set all the same, and the frame is shown. */
static void v26_ctm_readback_refused(struct kunit *test)
{
	struct v26_ctm *s = v26_ctm_setup(test);

	s->get_status = 1;
	KUNIT_EXPECT_EQ(test, v26_ctm_frame(s, true, 1ULL << 31), 0);
	KUNIT_ASSERT_FALSE(test, s->v26.failed);
	KUNIT_EXPECT_FALSE(test, s->v26.link.failed);
	KUNIT_ASSERT_EQ(test, s->calls, 4U);
	KUNIT_EXPECT_EQ(test, s->tags[1], A(422));
	KUNIT_EXPECT_EQ(test, s->tags[3], A(407));
	KUNIT_EXPECT_EQ(test, s->panel_red, 1ULL << 31);
	KUNIT_EXPECT_TRUE(test, s->v26.ctm_valid);
}

/* A lost call still ends the session before a swap is started. */
static void v26_ctm_call_lost(struct kunit *test)
{
	static const u32 lost[] = { A(423), A(422) };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(lost); i++) {
		struct v26_ctm *s = v26_ctm_setup(test);

		s->lost = lost[i];
		KUNIT_EXPECT_EQ(test, v26_ctm_frame(s, true, 1ULL << 31), -ETIMEDOUT);
		KUNIT_EXPECT_TRUE(test, s->v26.failed);
		KUNIT_EXPECT_TRUE(test, s->v26.link.failed);
		KUNIT_EXPECT_EQ(test, s->calls, i + 1);
		kunit_device_unregister(test, s->v26.dev);
	}
}

static struct kunit_case v26_ctm_cases[] = {
	KUNIT_CASE(v26_ctm_setter_refused),
	KUNIT_CASE(v26_ctm_readback_refused),
	KUNIT_CASE(v26_ctm_call_lost),
	{}
};

static struct kunit_suite v26_ctm_suite = {
	.name = "dcp_v26_ctm",
	.test_cases = v26_ctm_cases,
};

kunit_test_suite(v26_ctm_suite);
