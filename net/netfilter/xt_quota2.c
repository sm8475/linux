// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * xt_quota2 - byte or packet counters with a name, shared between rules
 *
 * From xtables-addons, by Jan Engelhardt <jengelh@medozas.de>, 2008, based on
 * xt_quota.c by Sam Johnston <samj@samj.net>. The message at the end of a
 * quota comes from the Android common kernel.
 */
#include <linux/cleanup.h>
#include <linux/kstrtox.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/proc_fs.h>
#include <linux/refcount.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <net/net_namespace.h>
#include <net/netlink.h>

#include <linux/netfilter/x_tables.h>
#include <linux/netfilter/xt_quota2.h>

struct xt_quota2_counter {
	u64 quota;
	spinlock_t lock; /* protects quota */
	struct list_head list;
	refcount_t ref;
	char name[sizeof_field(struct xt_quota_mtinfo2, name)];
};

/* Protects the list, and the proc files that belong to its entries. */
static DEFINE_MUTEX(counter_mutex);
static LIST_HEAD(counter_list);
static struct proc_dir_entry *proc_xt_quota;

#ifdef CONFIG_NETFILTER_XT_MATCH_QUOTA2_LOG
/* The message of the former ipt_ULOG, with the number that Android expects. */
#define QUOTA2_NL_EVENT	112
#define QUOTA2_NL_GROUP	1

struct ulog_packet_msg {
	unsigned long mark;
	long timestamp_sec;
	long timestamp_usec;
	unsigned int hook;
	char indev_name[IFNAMSIZ];
	char outdev_name[IFNAMSIZ];
	size_t data_len;
	char prefix[32];
	unsigned char mac_len;
	unsigned char mac[80];
	unsigned char payload[];
};

static struct sock *nflognl;

static void quota2_log(const struct xt_action_param *par, const char *name)
{
	struct ulog_packet_msg *pm;
	struct nlmsghdr *nlh;
	struct sk_buff *skb;

	skb = nlmsg_new(sizeof(*pm), GFP_ATOMIC);
	if (!skb)
		return;
	nlh = nlmsg_put(skb, 0, 0, QUOTA2_NL_EVENT, sizeof(*pm), 0);
	if (!nlh) {
		kfree_skb(skb);
		return;
	}
	pm = nlmsg_data(nlh);
	memset(pm, 0, sizeof(*pm));
	pm->hook = xt_hooknum(par);
	strscpy(pm->prefix, name);
	if (xt_in(par))
		strscpy(pm->indev_name, xt_in(par)->name);
	if (xt_out(par))
		strscpy(pm->outdev_name, xt_out(par)->name);
	nlmsg_end(skb, nlh);

	NETLINK_CB(skb).dst_group = QUOTA2_NL_GROUP;
	netlink_broadcast(nflognl, skb, 0, QUOTA2_NL_GROUP, GFP_ATOMIC);
}

static int __init quota2_log_init(void)
{
	nflognl = netlink_kernel_create(&init_net, NETLINK_NFLOG, NULL);
	return nflognl ? 0 : -ENOMEM;
}

static void quota2_log_exit(void)
{
	netlink_kernel_release(nflognl);
}
#else
static void quota2_log(const struct xt_action_param *par, const char *name) {}
static int __init quota2_log_init(void) { return 0; }
static void quota2_log_exit(void) {}
#endif

static ssize_t quota_proc_read(struct file *file, char __user *buf,
			       size_t size, loff_t *ppos)
{
	struct xt_quota2_counter *e = pde_data(file_inode(file));
	char tmp[24];
	size_t len;
	u64 quota;

	scoped_guard(spinlock_bh, &e->lock)
		quota = e->quota;
	len = scnprintf(tmp, sizeof(tmp), "%llu\n", quota);
	return simple_read_from_buffer(buf, size, ppos, tmp, len);
}

static ssize_t quota_proc_write(struct file *file, const char __user *buf,
				size_t size, loff_t *ppos)
{
	struct xt_quota2_counter *e = pde_data(file_inode(file));
	u64 quota;
	int ret;

	ret = kstrtou64_from_user(buf, size, 0, &quota);
	if (ret)
		return ret;
	scoped_guard(spinlock_bh, &e->lock)
		e->quota = quota;
	return size;
}

static const struct proc_ops quota_proc_ops = {
	.proc_read	= quota_proc_read,
	.proc_write	= quota_proc_write,
	.proc_lseek	= default_llseek,
};

static struct xt_quota2_counter *
quota2_get_counter(const struct xt_quota_mtinfo2 *q)
{
	struct xt_quota2_counter *e;

	guard(mutex)(&counter_mutex);
	if (*q->name) {
		list_for_each_entry(e, &counter_list, list) {
			if (!strcmp(e->name, q->name)) {
				refcount_inc(&e->ref);
				return e;
			}
		}
	}

	e = kzalloc_obj(*e, GFP_KERNEL_ACCOUNT);
	if (!e)
		return NULL;
	e->quota = q->quota;
	spin_lock_init(&e->lock);
	refcount_set(&e->ref, 1);
	INIT_LIST_HEAD(&e->list);
	strscpy(e->name, q->name);
	if (!*e->name)
		return e;

	if (!proc_create_data(e->name, 0644, proc_xt_quota, &quota_proc_ops, e)) {
		kfree(e);
		return NULL;
	}
	list_add_tail(&e->list, &counter_list);
	return e;
}

static int quota_mt2_check(const struct xt_mtchk_param *par)
{
	struct xt_quota_mtinfo2 *q = par->matchinfo;

	/* The names and the proc files are global. */
	if (!net_eq(par->net, &init_net))
		return -EINVAL;
	if (q->flags & ~XT_QUOTA2_MASK)
		return -EINVAL;
	if (strnlen(q->name, sizeof(q->name)) == sizeof(q->name) ||
	    *q->name == '.' || strchr(q->name, '/'))
		return -EINVAL;

	q->master = quota2_get_counter(q);
	return q->master ? 0 : -ENOMEM;
}

static void quota_mt2_destroy(const struct xt_mtdtor_param *par)
{
	struct xt_quota_mtinfo2 *q = par->matchinfo;
	struct xt_quota2_counter *e = q->master;

	guard(mutex)(&counter_mutex);
	if (!refcount_dec_and_test(&e->ref))
		return;
	if (*e->name) {
		list_del(&e->list);
		/* Waits for readers and writers. */
		remove_proc_entry(e->name, proc_xt_quota);
	}
	kfree(e);
}

static bool quota_mt2(const struct sk_buff *skb, struct xt_action_param *par)
{
	const struct xt_quota_mtinfo2 *q = par->matchinfo;
	struct xt_quota2_counter *e = q->master;
	unsigned int charge = q->flags & XT_QUOTA2_PACKET ? 1 : skb->len;
	bool no_change = q->flags & XT_QUOTA2_NO_CHANGE;
	bool ret = q->flags & XT_QUOTA2_INVERT;

	guard(spinlock_bh)(&e->lock);
	if (q->flags & XT_QUOTA2_GROW) {
		if (!no_change)
			e->quota += charge;
		return true;
	}
	if (e->quota > charge) {
		if (!no_change)
			e->quota -= charge;
		return !ret;
	}
	if (e->quota) {
		/* Used up just now. Small packets do not pass from here on either. */
		quota2_log(par, e->name);
		e->quota = 0;
	}
	return ret;
}

static struct xt_match quota_mt2_reg[] __read_mostly = {
	{
		.name		= "quota2",
		.revision	= 3,
		.family		= NFPROTO_IPV4,
		.checkentry	= quota_mt2_check,
		.match		= quota_mt2,
		.destroy	= quota_mt2_destroy,
		.matchsize	= sizeof(struct xt_quota_mtinfo2),
		.usersize	= offsetof(struct xt_quota_mtinfo2, master),
		.me		= THIS_MODULE,
	},
	{
		.name		= "quota2",
		.revision	= 3,
		.family		= NFPROTO_IPV6,
		.checkentry	= quota_mt2_check,
		.match		= quota_mt2,
		.destroy	= quota_mt2_destroy,
		.matchsize	= sizeof(struct xt_quota_mtinfo2),
		.usersize	= offsetof(struct xt_quota_mtinfo2, master),
		.me		= THIS_MODULE,
	},
};

static int __init quota_mt2_init(void)
{
	int ret;

	ret = quota2_log_init();
	if (ret)
		return ret;

	proc_xt_quota = proc_mkdir("xt_quota", init_net.proc_net);
	if (!proc_xt_quota) {
		ret = -ENOMEM;
		goto err_log;
	}

	ret = xt_register_matches(quota_mt2_reg, ARRAY_SIZE(quota_mt2_reg));
	if (ret)
		goto err_proc;
	return 0;

err_proc:
	remove_proc_entry("xt_quota", init_net.proc_net);
err_log:
	quota2_log_exit();
	return ret;
}

static void __exit quota_mt2_exit(void)
{
	xt_unregister_matches(quota_mt2_reg, ARRAY_SIZE(quota_mt2_reg));
	remove_proc_entry("xt_quota", init_net.proc_net);
	quota2_log_exit();
}

module_init(quota_mt2_init);
module_exit(quota_mt2_exit);
MODULE_DESCRIPTION("Xtables: named byte and packet quotas");
MODULE_AUTHOR("Sam Johnston <samj@samj.net>");
MODULE_AUTHOR("Jan Engelhardt <jengelh@medozas.de>");
MODULE_LICENSE("GPL");
MODULE_ALIAS("ipt_quota2");
MODULE_ALIAS("ip6t_quota2");
