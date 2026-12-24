/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef _XT_QUOTA2_H
#define _XT_QUOTA2_H

#include <linux/types.h>

/* The layout is shared with libxt_quota2 in iptables. */
enum xt_quota2_flags {
	XT_QUOTA2_INVERT	= 1 << 0,
	XT_QUOTA2_GROW		= 1 << 1,
	XT_QUOTA2_PACKET	= 1 << 2,
	XT_QUOTA2_NO_CHANGE	= 1 << 3,
	XT_QUOTA2_MASK		= 0x0F,
};

struct xt_quota2_counter;

struct xt_quota_mtinfo2 {
	char name[15];
	__u8 flags;

	/* Comparison-invariant */
	__aligned_u64 quota;

	/* Used internally by the kernel */
	struct xt_quota2_counter *master __aligned(8);
};

#endif /* _XT_QUOTA2_H */
