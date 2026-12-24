// SPDX-License-Identifier: GPL-2.0-only
/*
 * /dev/qseecom for Android's vendor services
 *
 * Qualcomm phones run trusted applications (TAs) in the secure world, QSEE.
 * Android's vendor services for keys, PINs and fingerprints reach them through
 * Qualcomm's libQSEEComAPI, which uses the ioctls of the vendor kernel's
 * /dev/qseecom. Mainline only has a client inside the kernel (uefisecapp). This
 * driver offers the part of the vendor interface that those services use, on top
 * of the calls in qcom_scm.c. It is not meant for upstream: the interface is the
 * vendor's.
 *
 * How it works:
 *  - A client loads a TA, shares a buffer with it and sends it requests.
 *  - While QSEE works on a request it can ask for a service, for example a file
 *    or the time. Other programs register as listeners and answer. The driver
 *    answers for the RPMB, the protected area of the storage chip, by itself.
 *  - Shared memory comes from two dma-buf heaps with the names the library opens:
 *    "qcom,qseecom-ta" for TA images and "qcom,qseecom" for the rest. Both take it
 *    from the memory-region of the device tree, which Linux can use for movable
 *    pages otherwise. QSEE only accepts memory with an SHM bridge, so every buffer
 *    has its own. All mappings are write-combined; there are no caches to clean.
 *  - QSEE takes a TA image only at the start of a bridge that begins at a 4 MiB
 *    boundary and covers whole 4 MiB blocks. The TA heap hands out such buffers.
 *  - The bootloader has already loaded QSEE's common library and set up its memory
 *    for TAs, so the driver does neither.
 *  - A sequence of calls (a request with all its listener answers, loading a TA,
 *    registering a listener) runs under one mutex: QSEE can't interleave them.
 *
 * What clients may do is limited by module parameters, which are fixed at load:
 *  - app_allowlist: the TAs that may be loaded, by the name the client uses. The
 *    name alone proves nothing, as QSEE takes a TA's identity from its signed
 *    image. So after a load the driver asks QSEE for the signed name, and shuts
 *    the TA down if it is not the expected one.
 *  - app_signed_names: client:signed pairs, for a TA whose signed name differs from
 *    the name its client uses. A pair alone doesn't allow anything.
 *  - listener_allowlist: the listener IDs that may register.
 *  - rpmb_read, rpmb_write: whether QSEE may read the RPMB, and which blocks of 256
 *    bytes it may write. A write can't be undone. Setting the RPMB key, which is
 *    possible once in the life of a chip, is always refused.
 * By default nothing is allowed.
 *
 * One limit is not a parameter: the key service (keymaster64) only gets the
 * commands in qsc_keymaster_cmds. It also has commands that replace or destroy the
 * attestation keys and device IDs of the phone for good.
 *
 * First written by johannSo for the OnePlus 7T Pro (omamobile/linux-omamobile, pull
 * request 283). The memory handling, the RPMB service and the command filter are new
 * for SM8475. In use on the Motorola ThinkPhone for keys, PIN and fingerprint.
 */

#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/ioctl.h>
#include <linux/jiffies.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/rpmb.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/wait.h>

#include "qcom_scm.h"	/* QCOM_SCM_ARGS() */

/* --- Safety gates and tunables --- */

static char *app_allowlist = "";
module_param(app_allowlist, charp, 0444);
MODULE_PARM_DESC(app_allowlist,
		 "Comma-separated TA names that may be loaded or bound (default: none)");

static char *app_signed_names = "";
module_param(app_signed_names, charp, 0444);
MODULE_PARM_DESC(app_signed_names,
		 "Comma-separated client:signed TA name pairs, where QSEE knows a TA by another name than its client loads it by (default: none)");

static char *listener_allowlist = "";
module_param(listener_allowlist, charp, 0444);
MODULE_PARM_DESC(listener_allowlist,
		 "Comma-separated listener IDs that may register (default: none)");

static bool rpmb_read;
module_param(rpmb_read, bool, 0444);
MODULE_PARM_DESC(rpmb_read,
		 "Let QSEE read RPMB (default: no)");

static char *rpmb_write = "";
module_param(rpmb_write, charp, 0444);
MODULE_PARM_DESC(rpmb_write,
		 "RPMB blocks that QSEE may write, first-last; needs rpmb_read (irreversible; default: none)");

static unsigned int listener_timeout_ms = 10000;
module_param(listener_timeout_ms, uint, 0444);
MODULE_PARM_DESC(listener_timeout_ms,
		 "How long a request waits for its listener's answer (ms)");

/* The RPMB service listener ID of libQSEEComAPI/qseecomd. */
#define QSC_LISTENER_RPMB		0x2000

/* --- Interface to user space, from uapi/linux/qseecom.h of the vendor kernel --- */

/*
 * For 64-bit user space: pointers have 8 bytes. The size of each struct is part of
 * its ioctl number.
 */
#define QSC_MAX_APP_NAME	64
#define QSC_MAX_ION_FD		4

struct qsc_register_listener_req {
	__u32 listener_id;
	__s32 ifd_data_fd;
	__u64 virt_sb_base;		/* void * */
	__u32 sb_size;
	__u32 __pad;
};

struct qsc_send_cmd_req {
	__u64 cmd_req_buf;		/* void * */
	__u32 cmd_req_len;
	__u32 __pad0;
	__u64 resp_buf;			/* void * */
	__u32 resp_len;
	__u32 __pad1;
};

struct qsc_ion_fd_info {
	__s32 fd;
	__u32 cmd_buf_offset;
};

struct qsc_send_modfd_cmd_req {
	__u64 cmd_req_buf;		/* void * */
	__u32 cmd_req_len;
	__u32 __pad0;
	__u64 resp_buf;			/* void * */
	__u32 resp_len;
	struct qsc_ion_fd_info ifd_data[QSC_MAX_ION_FD];
	__u32 __pad1;
};

struct qsc_send_resp_req {
	__u64 resp_buf;			/* void * */
	__u32 resp_len;
	__u32 __pad;
};

struct qsc_load_img_req {
	__u32 mdt_len;
	__u32 img_len;
	__s32 ifd_data_fd;
	char img_name[QSC_MAX_APP_NAME];
	__u32 app_arch;
	__u32 app_id;			/* out */
};

struct qsc_set_sb_mem_param_req {
	__s32 ifd_data_fd;
	__u32 __pad0;
	__u64 virt_sb_base;		/* void * */
	__u32 sb_len;
	__u32 __pad1;
};

struct qsc_qseos_version_req {
	__u32 qseos_version;		/* out */
};

struct qsc_app_load_query {
	char app_name[QSC_MAX_APP_NAME];
	__u32 app_id;			/* out */
	__u32 app_arch;
};

static_assert(sizeof(struct qsc_register_listener_req) == 24);
static_assert(sizeof(struct qsc_send_cmd_req) == 32);
static_assert(sizeof(struct qsc_send_modfd_cmd_req) == 64);
static_assert(sizeof(struct qsc_send_resp_req) == 16);
static_assert(sizeof(struct qsc_load_img_req) == 84);
static_assert(sizeof(struct qsc_set_sb_mem_param_req) == 24);
static_assert(sizeof(struct qsc_qseos_version_req) == 4);
static_assert(sizeof(struct qsc_app_load_query) == 72);

#define QSC_IOC_MAGIC			0x97
#define QSC_IOCTL_REGISTER_LISTENER_REQ	_IOWR(QSC_IOC_MAGIC, 1, struct qsc_register_listener_req)
#define QSC_IOCTL_UNREGISTER_LISTENER_REQ _IO(QSC_IOC_MAGIC, 2)
#define QSC_IOCTL_SEND_CMD_REQ		_IOWR(QSC_IOC_MAGIC, 3, struct qsc_send_cmd_req)
#define QSC_IOCTL_RECEIVE_REQ		_IO(QSC_IOC_MAGIC, 5)
#define QSC_IOCTL_SEND_RESP_REQ		_IO(QSC_IOC_MAGIC, 6)
#define QSC_IOCTL_LOAD_APP_REQ		_IOWR(QSC_IOC_MAGIC, 7, struct qsc_load_img_req)
#define QSC_IOCTL_SET_MEM_PARAM_REQ	_IOWR(QSC_IOC_MAGIC, 8, struct qsc_set_sb_mem_param_req)
#define QSC_IOCTL_UNLOAD_APP_REQ	_IO(QSC_IOC_MAGIC, 9)
#define QSC_IOCTL_GET_QSEOS_VERSION_REQ	_IOWR(QSC_IOC_MAGIC, 10, struct qsc_qseos_version_req)
#define QSC_IOCTL_PERF_ENABLE_REQ	_IO(QSC_IOC_MAGIC, 11)
#define QSC_IOCTL_PERF_DISABLE_REQ	_IO(QSC_IOC_MAGIC, 12)
#define QSC_IOCTL_APP_LOADED_QUERY_REQ	_IOWR(QSC_IOC_MAGIC, 15, struct qsc_app_load_query)
#define QSC_IOCTL_SET_BUS_SCALING_REQ	_IOWR(QSC_IOC_MAGIC, 23, int)
#define QSC_IOCTL_SEND_MODFD_CMD_64_REQ	_IOWR(QSC_IOC_MAGIC, 35, struct qsc_send_modfd_cmd_req)

/* --- Call IDs of the secure world: owner, service, command --- */

#define QSC_OWNER_TZ_APPS		48
#define QSC_OWNER_QSEE_OS		50
#define QSC_SVC_APP_ID_PLACEHOLDER	0
#define QSC_SVC_APP_MGR			1
#define QSC_SVC_LISTENER		2

/* TZ_APP_QSAPP_SEND_DATA_ID, as mainline's qcom_scm_qseecom_app_send */
#define QSC_CMD_APP_SEND		1
/* TZ_OS_APP_START_ID, args mdt_len, img_len, image address */
#define QSC_CMD_APP_START		1
/* TZ_OS_APP_SHUTDOWN_ID, arg app_id */
#define QSC_CMD_APP_SHUTDOWN		2
/* TZ_OS_REGISTER_LISTENER_ID (1) / ..._SMCINVOKE_ID (6) */
#define QSC_CMD_LISTENER_REGISTER	1
#define QSC_CMD_LISTENER_REGISTER_SMCI	6
/* TZ_OS_DEREGISTER_LISTENER_ID, arg listener_id */
#define QSC_CMD_LISTENER_DEREGISTER	2
/* TZ_OS_LISTENER_RESPONSE_HANDLER_ID, args listener_id, status */
#define QSC_CMD_LISTENER_RESPONSE	3
/* TZ_OS_CONTINUE_BLOCKED_REQUEST_ID, arg blocked session */
#define QSC_CMD_CONTINUE_BLOCKED	4
#define QSC_CMD_CONTINUE_BLOCKED_SMCI	7

/* Results, as in qcom_scm.c */
#define QSC_RESULT_SUCCESS		0
#define QSC_RESULT_INCOMPLETE		1
#define QSC_RESULT_BLOCKED_ON_LISTENER	2
#define QSC_RESULT_FAILURE		0xffffffffU
#define QSC_RES_APP_ID			0xee01
#define QSC_RES_LISTENER_ID		0xee02

/* The version that the library expects, see qsc_ioctl() */
#define QSC_QSEOS_VERSION_14		0x14

/* A runaway exchange with QSEE ends here rather than looping forever. */
#define QSC_MAX_ROUND_TRIPS		1024

/* --- State --- */

#define QSC_IMAGE_ALIGN		SZ_4M	/* see the top */
#define QSC_MAX_BUF		SZ_64M
#define QSC_MAX_BOUNCE		SZ_128K	/* the key services share 40 KiB */
#define QSC_TA_HEAP		"qcom,qseecom-ta"

struct qsc_buf {
	struct qsc *qsc;
	phys_addr_t phys;
	void *kva;
	size_t len;
	u64 bridge;		/* handle of its SHM bridge */
	void *raw;		/* start of the allocation, at or before kva */
	dma_addr_t raw_dma;
	size_t raw_len;
};

/* A shared buffer as one client sees it: a dma-buf of ours and its user VA. */
struct qsc_sb {
	struct dma_buf *dmabuf;		/* reference held, or NULL */
	struct qsc_buf *buf;
	u64 user_base;
	size_t len;
};

enum qsc_listener_state {
	QSC_L_IDLE,		/* no request */
	QSC_L_PENDING,		/* TZ has a request; RECEIVE_REQ not yet back */
	QSC_L_SERVING,		/* the listener has it */
	QSC_L_DONE,		/* the listener has answered */
};

struct qsc_listener {
	struct kref ref;
	struct list_head node;		/* qsc->listeners, under lock */
	struct qsc *qsc;
	u32 id;
	struct qsc_sb sb;		/* fixed while registered */
	enum qsc_listener_state state;	/* under qsc->lock */
	bool aborted;			/* under qsc->lock */
	wait_queue_head_t rcv_wq;
	wait_queue_head_t rsp_wq;
};

struct qsc_app {
	struct list_head node;		/* qsc->apps, under cmd_mutex */
	char name[QSC_MAX_APP_NAME];
	u32 app_id;
	unsigned int users;
	bool ours;			/* loaded by this driver: we may shut it down */
	const struct qsc_cmd_filter *filter;	/* NULL: any command */
};

struct qsc {
	struct device *dev;
	struct miscdevice misc;
	bool smcinvoke;			/* QSEE has the smcinvoke listener calls */

	struct mutex cmd_mutex;		/* one QSEE sequence at a time; apps */
	struct list_head apps;
	spinlock_t lock;		/* listeners and their state */
	struct list_head listeners;
	/*
	 * Listeners QSEE failed to deregister, under cmd_mutex. Never freed:
	 * each holds its buffer's dma-buf until reboot (qsc_unregister_listener).
	 */
	struct list_head kept;
	struct qsc_rpmb *rpmb;		/* the RPMB listener, if enabled */
};

/* The kernel's RPMB listener, under cmd_mutex */
struct qsc_rpmb {
	struct qsc_buf *buf;		/* shared with QSEE, not with userspace */
	struct rpmb_dev *rdev;		/* found when QSEE first asks */
	bool may_write;			/* the blocks from first to last */
	u16 first;
	u16 last;
};

/* One open /dev/qseecom */
struct qsc_client {
	struct qsc *qsc;
	struct mutex lock;		/* the fields below */
	struct qsc_sb sb;		/* SET_MEM_PARAM */
	struct qsc_app *app;		/* LOAD_APP or a bound APP_LOADED_QUERY */
	struct qsc_buf *bounce;		/* requests to a filtered app */
	struct qsc_listener *listener;	/* REGISTER_LISTENER */
};

/* --- Command filter --- */

/*
 * What Android's keymint and gatekeeper services send to the key service: the
 * first word of a request. Each command exists in up to three encodings (1xx,
 * 21xx or 22xx, 31xx); KeymasterClient.c of Qualcomm's boot loader names the
 * first. Left out on purpose: root of trust, device state, write protection and
 * boot state (201 to 204, 206, 208; the boot loader's), installing attestation
 * keys (209, 214), device IDs (20a, 220a), destroying them (20b, 220b), closing
 * the provisioning (20c, 220c, 2218), deleting all keys (10e, 210e), and
 * deleting PINs (1003, 1004, 21003, 21004).
 */
static const u32 qsc_keymaster_cmds[] = {
	0x0200, 0x0207,			/* version of the app, of the client */
	0x0108, 0x2108, 0x3108,		/* generate key */
	0x0109, 0x2109,			/* key characteristics */
	0x010b, 0x210b, 0x310b,		/* import key */
	0x010c, 0x210c,			/* export public key */
	0x010d, 0x210d,			/* delete one key */
	0x010f, 0x210f, 0x310f,		/* begin */
	0x0111, 0x2111, 0x3111,		/* update */
	0x0112, 0x2112, 0x3112,		/* finish */
	0x0113, 0x2113,			/* abort */
	0x0114, 0x2114,			/* upgrade key */
	0x0115, 0x2115,			/* attest key */
	0x0116, 0x2116,			/* OS version and patch level */
	0x0117, 0x2117, 0x3117,		/* import wrapped key */
	0x0118, 0x2118,			/* verify authorization */
	0x2119, 0x211c,			/* early boot ended */
	0x211a, 0x211d,			/* device locked; time stamp */
	0x311b,				/* update associated data */
	0x311c,				/* time stamp */
	0x311d,				/* storage key to ephemeral key */
	0x311e,				/* certificate request */
	0x020e, 0x220e, 0x020f, 0x220f,	/* shared HMAC key */
	0x0215,				/* date support */
	0x1001, 0x21001,		/* enroll PIN */
	0x1002, 0x21002,		/* verify PIN */
};

struct qsc_cmd_filter {
	const char *signed_name;
	const u32 *cmds;
	unsigned int num;
};

static const struct qsc_cmd_filter qsc_cmd_filters[] = {
	{ "keymaster64", qsc_keymaster_cmds, ARRAY_SIZE(qsc_keymaster_cmds) },
};

static const struct qsc_cmd_filter *qsc_cmd_filter_find(const char *signed_name)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(qsc_cmd_filters); i++)
		if (!strcmp(qsc_cmd_filters[i].signed_name, signed_name))
			return &qsc_cmd_filters[i];
	return NULL;
}

/* The key that proves a PIN or a finger, wrapped for one trusted app */
#define QSC_KM_GET_AUTH_KEY		0x0205
#define QSC_KM_AUTH_FINGERPRINT		2

static bool qsc_cmd_allowed(const struct qsc_cmd_filter *filter, const void *req,
			    size_t len)
{
	const __le32 *word = req;
	u32 cmd = le32_to_cpu(word[0]);
	unsigned int i;

	/* Only for the fingerprint app, not for other ways to log in */
	if (cmd == QSC_KM_GET_AUTH_KEY)
		return len >= 2 * sizeof(*word) &&
		       le32_to_cpu(word[1]) == QSC_KM_AUTH_FINGERPRINT;

	for (i = 0; i < filter->num; i++)
		if (filter->cmds[i] == cmd)
			return true;
	return false;
}

/* --- Allowlists --- */

static bool qsc_token_next(const char **list, char *tok, size_t size)
{
	const char *s = *list, *e;
	size_t n;

	while (*s == ',' || *s == ' ')
		s++;
	if (!*s)
		return false;
	e = strchrnul(s, ',');
	n = e - s;
	while (n && s[n - 1] == ' ')
		n--;
	*list = e;
	if (n >= size)
		n = size - 1;	/* too long to match anything real */
	memcpy(tok, s, n);
	tok[n] = '\0';
	return true;
}

static bool qsc_app_allowed(const char *name)
{
	const char *list = app_allowlist ?: "";
	char tok[QSC_MAX_APP_NAME];

	while (qsc_token_next(&list, tok, sizeof(tok)))
		if (!strcmp(tok, name))
			return true;
	return false;
}

/*
 * The name QSEE knows the TA @name by: its pair in app_signed_names, or
 * @name itself.
 */
static void qsc_app_signed_name(const char *name, char *signed_name)
{
	const char *list = app_signed_names ?: "";
	char tok[2 * QSC_MAX_APP_NAME];
	char *sep;

	while (qsc_token_next(&list, tok, sizeof(tok))) {
		sep = strchr(tok, ':');
		if (!sep || sep == tok || !sep[1])
			continue;
		*sep = '\0';
		if (!strcmp(tok, name) && strlen(sep + 1) < QSC_MAX_APP_NAME) {
			strscpy(signed_name, sep + 1, QSC_MAX_APP_NAME);
			return;
		}
	}
	strscpy(signed_name, name, QSC_MAX_APP_NAME);
}

static bool qsc_listener_allowed(u32 id)
{
	const char *list = listener_allowlist ?: "";
	char tok[16];
	u32 v;

	if (id == QSC_LISTENER_RPMB)
		return false;
	while (qsc_token_next(&list, tok, sizeof(tok)))
		if (!kstrtou32(tok, 0, &v) && v == id)
			return true;
	return false;
}

/* --- dma-buf heaps --- */

static struct sg_table *qsc_dmabuf_map(struct dma_buf_attachment *attach,
				       enum dma_data_direction dir)
{
	/* CPU mmap and this driver only; no device attaches to these. */
	return ERR_PTR(-EOPNOTSUPP);
}

static void qsc_dmabuf_unmap(struct dma_buf_attachment *attach,
			     struct sg_table *sgt, enum dma_data_direction dir)
{
}

static void qsc_buf_free(struct qsc_buf *buf)
{
	memset(buf->kva, 0, buf->len);
	qcom_tzmem_shm_bridge_delete(buf->bridge);
	dma_free_coherent(buf->qsc->dev, buf->raw_len, buf->raw, buf->raw_dma);
	kfree(buf);
}

/*
 * Zeroed memory with its own SHM bridge. CMA aligns to less than an image
 * needs: @align, if not 0, leaves room to do it here.
 */
static struct qsc_buf *qsc_buf_alloc(struct qsc *qsc, size_t len, size_t align)
{
	struct qsc_buf *buf;
	int ret;

	buf = kzalloc_obj(*buf);
	if (!buf)
		return ERR_PTR(-ENOMEM);
	buf->qsc = qsc;
	buf->len = len;
	/* No IOMMU: the DMA address is the physical one, as in tzmem. */
	buf->raw_len = len + align;
	buf->raw = dma_alloc_coherent(qsc->dev, buf->raw_len, &buf->raw_dma,
				      GFP_KERNEL);
	if (!buf->raw) {
		ret = -ENOMEM;
		goto err_free;
	}
	buf->phys = align ? ALIGN(buf->raw_dma, align) : buf->raw_dma;
	buf->kva = buf->raw + (buf->phys - buf->raw_dma);
	ret = qcom_tzmem_shm_bridge_create(buf->phys, len, &buf->bridge);
	if (ret)
		goto err_dma;
	return buf;

err_dma:
	dma_free_coherent(qsc->dev, buf->raw_len, buf->raw, buf->raw_dma);
err_free:
	kfree(buf);
	return ERR_PTR(ret);
}

static void qsc_dmabuf_release(struct dma_buf *dmabuf)
{
	qsc_buf_free(dmabuf->priv);
}

static int qsc_dmabuf_mmap(struct dma_buf *dmabuf, struct vm_area_struct *vma)
{
	struct qsc_buf *buf = dmabuf->priv;

	vm_flags_set(vma, VM_DONTDUMP);
	return dma_mmap_coherent(buf->qsc->dev, vma, buf->kva, buf->phys,
				 buf->len);
}

/* Write-combined on both sides: nothing to flush or invalidate. */
static int qsc_dmabuf_begin_cpu(struct dma_buf *dmabuf,
				enum dma_data_direction dir)
{
	return 0;
}

static int qsc_dmabuf_end_cpu(struct dma_buf *dmabuf,
			      enum dma_data_direction dir)
{
	return 0;
}

static const struct dma_buf_ops qsc_dmabuf_ops = {
	.map_dma_buf = qsc_dmabuf_map,
	.unmap_dma_buf = qsc_dmabuf_unmap,
	.release = qsc_dmabuf_release,
	.mmap = qsc_dmabuf_mmap,
	.begin_cpu_access = qsc_dmabuf_begin_cpu,
	.end_cpu_access = qsc_dmabuf_end_cpu,
};

static struct dma_buf *qsc_heap_allocate(struct dma_heap *heap,
					 unsigned long len, u32 fd_flags,
					 u64 heap_flags)
{
	struct qsc *qsc = dma_heap_get_drvdata(heap);
	DEFINE_DMA_BUF_EXPORT_INFO(exp);
	struct dma_buf *dmabuf;
	struct qsc_buf *buf;
	size_t align = 0;

	if (len > QSC_MAX_BUF)
		return ERR_PTR(-EINVAL);
	len = PAGE_ALIGN(len);
	if (!strcmp(dma_heap_get_name(heap), QSC_TA_HEAP)) {
		len = ALIGN(len, QSC_IMAGE_ALIGN);
		align = QSC_IMAGE_ALIGN;
	}
	if (!len)
		return ERR_PTR(-EINVAL);
	buf = qsc_buf_alloc(qsc, len, align);
	if (IS_ERR(buf))
		return ERR_CAST(buf);

	exp.exp_name = dma_heap_get_name(heap);
	exp.ops = &qsc_dmabuf_ops;
	exp.size = len;
	exp.flags = fd_flags;
	exp.priv = buf;
	dmabuf = dma_buf_export(&exp);
	if (IS_ERR(dmabuf))
		qsc_buf_free(buf);
	return dmabuf;
}

static const struct dma_heap_ops qsc_heap_ops = {
	.allocate = qsc_heap_allocate,
};

/* A dma-buf of ours by fd, with a reference; anything else is refused. */
static struct dma_buf *qsc_dmabuf_get(struct qsc *qsc, int fd)
{
	struct dma_buf *dmabuf = dma_buf_get(fd);

	if (IS_ERR(dmabuf))
		return dmabuf;
	if (dmabuf->ops != &qsc_dmabuf_ops) {
		dma_buf_put(dmabuf);
		dev_warn_ratelimited(qsc->dev, "fd %d is not a qseecom buffer\n", fd);
		return ERR_PTR(-EINVAL);
	}
	return dmabuf;
}

static int qsc_sb_set(struct qsc *qsc, struct qsc_sb *sb, int fd,
		      u64 user_base, u32 len)
{
	struct dma_buf *dmabuf;
	struct qsc_buf *buf;

	if (!len || !user_base)
		return -EINVAL;
	dmabuf = qsc_dmabuf_get(qsc, fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);
	buf = dmabuf->priv;
	if (len > buf->len) {
		dma_buf_put(dmabuf);
		return -EINVAL;
	}
	sb->dmabuf = dmabuf;
	sb->buf = buf;
	sb->user_base = user_base;
	sb->len = len;
	return 0;
}

static void qsc_sb_clear(struct qsc_sb *sb)
{
	if (sb->dmabuf)
		dma_buf_put(sb->dmabuf);
	memset(sb, 0, sizeof(*sb));
}

/* Offset of [uptr, uptr + len) inside the shared buffer, or -EINVAL. */
static long qsc_sb_offset(const struct qsc_sb *sb, u64 uptr, u32 len)
{
	u64 off;

	if (!sb->dmabuf || !len || uptr < sb->user_base)
		return -EINVAL;
	off = uptr - sb->user_base;
	if (off >= sb->len || len > sb->len - off)
		return -EINVAL;
	return off;
}

/* --- QSEE calls and the listener round trips --- */

static int qsc_call(u32 owner, u32 svc, u32 cmd, u32 arginfo,
		    const u64 *args, unsigned int nargs,
		    struct qcom_scm_qseecom_raw_res *res)
{
	return qcom_scm_qseecom_raw_call(owner, svc, cmd, arginfo, args, nargs,
					 res);
}

/* Tell QSEE about a listener and its buffer. cmd_mutex held. */
static int qsc_listener_start(struct qsc *qsc, u32 id, phys_addr_t phys,
			      size_t len)
{
	struct qcom_scm_qseecom_raw_res res = {};
	u64 args[3] = { id, phys, len };
	int ret;

	lockdep_assert_held(&qsc->cmd_mutex);

	/* As the vendor kernel: the newer smcinvoke call first, then the plain one */
	ret = qsc_call(QSC_OWNER_QSEE_OS, QSC_SVC_LISTENER,
		       QSC_CMD_LISTENER_REGISTER_SMCI,
		       QCOM_SCM_ARGS(3, QCOM_SCM_VAL, QCOM_SCM_RW, QCOM_SCM_VAL),
		       args, 3, &res);
	qsc->smcinvoke = ret != -EIO && ret != -EOPNOTSUPP;
	if (!qsc->smcinvoke)
		ret = qsc_call(QSC_OWNER_QSEE_OS, QSC_SVC_LISTENER,
			       QSC_CMD_LISTENER_REGISTER,
			       QCOM_SCM_ARGS(3, QCOM_SCM_VAL, QCOM_SCM_RW,
					     QCOM_SCM_VAL),
			       args, 3, &res);
	if (!ret && (u32)res.result != QSC_RESULT_SUCCESS)
		ret = -EIO;
	if (ret)
		dev_warn(qsc->dev, "listener 0x%x: register failed: %d (QSEE result 0x%llx, %zu bytes at %pa)\n",
			 id, ret, res.result, len, &phys);
	return ret;
}

/* --- RPMB listener --- */

/*
 * The requests and answers of QSEE's RPMB listener, as in Qualcomm's
 * minkipc (listeners/librpmbservice). An answer replaces its request in the
 * shared buffer. Frames are the 512 bytes of the JEDEC standards.
 */
#define QSC_RPMB_BUF		0x7000
#define QSC_RPMB_INIT		0x101
#define QSC_RPMB_READ		0x102
#define QSC_RPMB_WRITE		0x103
#define QSC_RPMB_PARTITION	0x104
#define QSC_RPMB_DEV_UFS	9
#define QSC_RPMB_ERROR		0xffffffffU
#define QSC_RPMB_SECTORS_PER_UNIT	(SZ_128K / SZ_512)

struct qsc_rpmb_init_rsp {
	__le32 cmd;
	__le32 version;
	__le32 status;
	__le32 sectors;
	__le32 max_frames;
	/* version 2 */
	__le32 dev_type;
	__le32 reserved[4];
};

struct qsc_rpmb_rw_req {
	__le32 cmd;
	__le32 frames;
	__le32 len;
	__le32 offset;
	__le32 version;
	__le32 max_frames;
};

struct qsc_rpmb_rw_rsp {
	__le32 cmd;
	__le32 status;
	__le32 len;
	__le32 offset;
	__le32 version;
};

static_assert(sizeof(struct qsc_rpmb_init_rsp) == 40);
static_assert(sizeof(struct qsc_rpmb_rw_req) == 24);
static_assert(sizeof(struct qsc_rpmb_rw_rsp) == 20);
static_assert(sizeof(struct rpmb_frame) == 512);

/* QSEE keeps its data in region 0, the only one before UFS 3.0. */
static int qsc_rpmb_match(struct device *dev, const void *data)
{
	return to_rpmb_dev(dev)->descr.type == RPMB_TYPE_UFS &&
	       !strcmp(dev_name(dev->parent), "ufs_rpmb0");
}

static bool qsc_rpmb_find(struct qsc_rpmb *r)
{
	if (!r->rdev)
		r->rdev = rpmb_dev_find_device(NULL, NULL, qsc_rpmb_match);
	if (r->rdev && !r->rdev->descr.reliable_wr_count) {
		rpmb_dev_put(r->rdev);
		r->rdev = NULL;
	}
	return r->rdev;
}

static void qsc_rpmb_init_req(struct qsc *qsc, void *kva)
{
	struct qsc_rpmb *r = qsc->rpmb;
	struct qsc_rpmb_init_rsp rsp = {};
	u32 version = le32_to_cpu(((__le32 *)kva)[1]);

	qsc_rpmb_find(r);
	rsp.cmd = cpu_to_le32(QSC_RPMB_INIT);
	rsp.version = cpu_to_le32(version >= 2 ? 2 : 1);
	if (r->rdev && version) {
		rsp.sectors = cpu_to_le32(r->rdev->descr.capacity *
					  QSC_RPMB_SECTORS_PER_UNIT);
		rsp.max_frames = cpu_to_le32(r->rdev->descr.reliable_wr_count);
		rsp.dev_type = cpu_to_le32(QSC_RPMB_DEV_UFS);
	} else {
		rsp.status = cpu_to_le32(QSC_RPMB_ERROR);
	}
	dev_dbg(qsc->dev, "RPMB init: version %u, %u sectors, %u frames at once\n",
		version, le32_to_cpu(rsp.sectors), le32_to_cpu(rsp.max_frames));
	memcpy(kva, &rsp, version >= 2 ? sizeof(rsp) :
	       offsetof(struct qsc_rpmb_init_rsp, dev_type));
}

/* All frames of a write carry its address and length. */
static bool qsc_rpmb_write_ok(const struct qsc_rpmb *r,
			      const struct rpmb_frame *req, u32 frames)
{
	u32 first = be16_to_cpu(req->addr), i;

	if (!r->may_write || first < r->first || first + frames - 1 > r->last)
		return false;
	for (i = 0; i < frames; i++)
		if (be16_to_cpu(req[i].req_resp) != RPMB_WRITE_DATA ||
		    be16_to_cpu(req[i].addr) != first ||
		    be16_to_cpu(req[i].block_count) != frames)
			return false;
	return true;
}

/*
 * Pass on one request, already copied out of the shared buffer. This is the
 * only place that sends anything to the RPMB, and only these types of request
 * get through.
 */
static int qsc_rpmb_route(struct qsc *qsc, struct rpmb_frame *req,
			  u32 req_frames, struct rpmb_frame *rsp,
			  u32 rsp_frames)
{
	u16 type = be16_to_cpu(req->req_resp);
	bool ok = false;
	int ret;

	switch (type) {
	case RPMB_READ_DATA:
		ok = req_frames == 1;
		break;
	case RPMB_GET_WRITE_COUNTER:
		ok = req_frames == 1 && rsp_frames == 1;
		break;
	case RPMB_WRITE_DATA:
		ok = rsp_frames == 1 &&
		     qsc_rpmb_write_ok(qsc->rpmb, req, req_frames);
		break;
	}
	if (!ok) {
		dev_warn(qsc->dev, "RPMB request type 0x%x, block 0x%x, %u frames for %u: refused\n",
			 type, be16_to_cpu(req->addr), req_frames, rsp_frames);
		return -EPERM;
	}

	ret = rpmb_route_frames(qsc->rpmb->rdev, (u8 *)req,
				req_frames * sizeof(*req), (u8 *)rsp,
				rsp_frames * sizeof(*rsp));
	dev_dbg(qsc->dev, "RPMB request type 0x%x, block 0x%x, %u frames for %u: %d, result 0x%x\n",
		type, be16_to_cpu(req->addr), req_frames, rsp_frames, ret,
		be16_to_cpu(rsp[rsp_frames - 1].result));
	return ret;
}

static int qsc_rpmb_read(struct qsc *qsc, void *kva,
			 const struct qsc_rpmb_rw_req *hdr, u32 *len)
{
	u32 frames = le32_to_cpu(hdr->frames), off = le32_to_cpu(hdr->offset);
	struct qsc_rpmb *r = qsc->rpmb;
	struct rpmb_frame *req, *rsp;
	u32 max, trips, i, n, done = 0;
	int ret = 0;

	/* QSEE may skip the init request: the boot loader has served one. */
	if (!qsc_rpmb_find(r))
		return -ENODEV;
	if (!frames || frames > (r->buf->len - sizeof(struct qsc_rpmb_rw_rsp)) /
				sizeof(*rsp))
		return -EINVAL;
	max = r->rdev->descr.reliable_wr_count;
	trips = DIV_ROUND_UP(frames, max);
	if (off < sizeof(*hdr) || off > r->buf->len ||
	    trips * sizeof(*req) > r->buf->len - off)
		return -EINVAL;

	/* One request frame for each trip; the answers go out in one piece. */
	req = kmemdup_array(kva + off, trips, sizeof(*req), GFP_KERNEL);
	rsp = kcalloc(frames, sizeof(*rsp), GFP_KERNEL);
	if (!req || !rsp)
		ret = -ENOMEM;
	for (i = 0; !ret && i < trips; i++, done += n) {
		n = min(frames - done, max);
		if (be16_to_cpu(req[i].req_resp) == RPMB_WRITE_DATA)
			ret = -EPERM;
		else
			ret = qsc_rpmb_route(qsc, &req[i], 1, &rsp[done], n);
	}
	if (!ret) {
		*len = frames * sizeof(*rsp);
		memcpy(kva + sizeof(struct qsc_rpmb_rw_rsp), rsp, *len);
	}
	kfree(rsp);
	kfree(req);
	return ret;
}

/* One write, as large as the device takes at once. QSEE checks the answer. */
static int qsc_rpmb_do_write(struct qsc *qsc, void *kva,
			     const struct qsc_rpmb_rw_req *hdr, u32 *len)
{
	u32 frames = le32_to_cpu(hdr->frames), off = le32_to_cpu(hdr->offset);
	struct qsc_rpmb *r = qsc->rpmb;
	struct rpmb_frame *req, *rsp;
	int ret;

	if (!qsc_rpmb_find(r))
		return -ENODEV;
	if (!frames || frames > r->rdev->descr.reliable_wr_count ||
	    frames > le32_to_cpu(hdr->max_frames))
		return -EINVAL;
	if (off < sizeof(*hdr) || off > r->buf->len ||
	    frames * sizeof(*req) > r->buf->len - off)
		return -EINVAL;

	req = kmemdup_array(kva + off, frames, sizeof(*req), GFP_KERNEL);
	rsp = kzalloc_obj(*rsp);
	if (!req || !rsp)
		ret = -ENOMEM;
	else
		ret = qsc_rpmb_route(qsc, req, frames, rsp, 1);
	if (!ret) {
		*len = sizeof(*rsp);
		memcpy(kva + sizeof(struct qsc_rpmb_rw_rsp), rsp, *len);
	}
	kfree(rsp);
	kfree(req);
	return ret;
}

/* Answer QSEE's request. Failures are in the answer, as in minkipc. */
static u32 qsc_rpmb_serve(struct qsc *qsc)
{
	void *kva = qsc->rpmb->buf->kva;
	struct qsc_rpmb_rw_rsp rsp = {};
	struct qsc_rpmb_rw_req hdr;
	u32 len = 0;
	int ret;

	lockdep_assert_held(&qsc->cmd_mutex);

	memcpy(&hdr, kva, sizeof(hdr));
	dev_dbg(qsc->dev, "RPMB command 0x%x: 0x%x 0x%x 0x%x\n",
		le32_to_cpu(hdr.cmd), le32_to_cpu(hdr.frames),
		le32_to_cpu(hdr.len), le32_to_cpu(hdr.offset));
	switch (le32_to_cpu(hdr.cmd)) {
	case QSC_RPMB_INIT:
		qsc_rpmb_init_req(qsc, kva);
		return QSC_RESULT_SUCCESS;
	case QSC_RPMB_READ:
		ret = qsc_rpmb_read(qsc, kva, &hdr, &len);
		break;
	case QSC_RPMB_WRITE:
		ret = qsc_rpmb_do_write(qsc, kva, &hdr, &len);
		break;
	case QSC_RPMB_PARTITION: {
		/* cmd, status, number of partitions, offset; there are none */
		__le32 none[4] = { hdr.cmd, cpu_to_le32(QSC_RPMB_ERROR), 0,
				   cpu_to_le32(sizeof(none)) };

		memcpy(kva, none, sizeof(none));
		return QSC_RESULT_SUCCESS;
	}
	default:
		dev_warn(qsc->dev, "RPMB command 0x%x: unknown\n",
			 le32_to_cpu(hdr.cmd));
		return QSC_RESULT_FAILURE;
	}

	if (ret)
		dev_warn_ratelimited(qsc->dev, "RPMB command 0x%x failed: %d\n",
				     le32_to_cpu(hdr.cmd), ret);
	rsp.cmd = hdr.cmd;
	rsp.status = ret ? cpu_to_le32(QSC_RPMB_ERROR) : 0;
	rsp.len = cpu_to_le32(len);
	rsp.offset = cpu_to_le32(sizeof(rsp));
	rsp.version = hdr.version;
	memcpy(kva, &rsp, sizeof(rsp));
	return QSC_RESULT_SUCCESS;
}

/* Register the RPMB listener. It stays until reboot, like the module. */
static int qsc_rpmb_start(struct qsc *qsc)
{
	struct qsc_rpmb *r;
	int ret;

	r = devm_kzalloc(qsc->dev, sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;
	if (rpmb_write && *rpmb_write) {
		if (sscanf(rpmb_write, "%hi-%hi", &r->first, &r->last) != 2 ||
		    r->first > r->last) {
			dev_err(qsc->dev, "rpmb_write \"%s\": not first-last\n",
				rpmb_write);
			return -EINVAL;
		}
		r->may_write = true;
	}
	r->buf = qsc_buf_alloc(qsc, QSC_RPMB_BUF, 0);
	if (IS_ERR(r->buf))
		return PTR_ERR(r->buf);

	mutex_lock(&qsc->cmd_mutex);
	ret = qsc_listener_start(qsc, QSC_LISTENER_RPMB, r->buf->phys,
				 r->buf->len);
	if (!ret)
		qsc->rpmb = r;
	mutex_unlock(&qsc->cmd_mutex);
	if (ret)
		qsc_buf_free(r->buf);
	return ret;
}

static void qsc_listener_free(struct kref *ref)
{
	struct qsc_listener *l = container_of(ref, struct qsc_listener, ref);

	qsc_sb_clear(&l->sb);
	kfree(l);
}

static void qsc_listener_put(struct qsc_listener *l)
{
	kref_put(&l->ref, qsc_listener_free);
}

static struct qsc_listener *qsc_listener_find(struct qsc *qsc, u32 id)
{
	struct qsc_listener *l;

	spin_lock(&qsc->lock);
	list_for_each_entry(l, &qsc->listeners, node) {
		if (l->id == id && !l->aborted) {
			kref_get(&l->ref);
			spin_unlock(&qsc->lock);
			return l;
		}
	}
	spin_unlock(&qsc->lock);
	return NULL;
}

/*
 * Hand TZ's request to listener @id and wait for its answer. Returns the
 * status to report back to TZ: success only if the listener answered.
 */
static u32 qsc_listener_serve(struct qsc *qsc, u32 id)
{
	u32 status = QSC_RESULT_FAILURE;
	struct qsc_listener *l;
	long left;

	if (id == QSC_LISTENER_RPMB && qsc->rpmb)
		return qsc_rpmb_serve(qsc);

	l = qsc_listener_find(qsc, id);
	if (!l) {
		dev_warn_ratelimited(qsc->dev,
				     "request for listener 0x%x, which isn't registered\n",
				     id);
		return status;
	}

	spin_lock(&qsc->lock);
	l->state = QSC_L_PENDING;
	spin_unlock(&qsc->lock);
	wake_up_interruptible(&l->rcv_wq);

	left = wait_event_interruptible_timeout(l->rsp_wq,
						READ_ONCE(l->state) == QSC_L_DONE ||
						READ_ONCE(l->aborted),
						msecs_to_jiffies(listener_timeout_ms));

	spin_lock(&qsc->lock);
	if (l->state == QSC_L_DONE)
		status = QSC_RESULT_SUCCESS;
	l->state = QSC_L_IDLE;	/* a late answer is refused */
	spin_unlock(&qsc->lock);

	if (status != QSC_RESULT_SUCCESS)
		dev_warn_ratelimited(qsc->dev, "listener 0x%x: %s, answering failure\n",
				     id, left == 0 ? "timed out" :
				     left < 0 ? "interrupted" : "gone");
	qsc_listener_put(l);
	return status;
}

/*
 * Finish an exchange that QSEE answered with @res: serve listeners while it
 * is incomplete and continue it while it is blocked. Leaves the final result
 * in @res. Called with cmd_mutex held.
 */
static int qsc_finish(struct qsc *qsc, struct qcom_scm_qseecom_raw_res *res)
{
	unsigned int trips;
	u64 args[2];
	int ret;

	lockdep_assert_held(&qsc->cmd_mutex);

	for (trips = 0; trips < QSC_MAX_ROUND_TRIPS; trips++) {
		switch ((u32)res->result) {
		case QSC_RESULT_SUCCESS:
			return 0;
		case QSC_RESULT_INCOMPLETE:
			if (res->resp_type != QSC_RES_LISTENER_ID)
				dev_dbg(qsc->dev, "incomplete with type 0x%llx\n",
					res->resp_type);
			args[0] = (u32)res->data;		/* listener */
			args[1] = qsc_listener_serve(qsc, args[0]);
			dev_dbg(qsc->dev, "listener 0x%llx served: %lld\n",
				args[0], (long long)args[1]);
			ret = qsc_call(QSC_OWNER_QSEE_OS, QSC_SVC_LISTENER,
				       QSC_CMD_LISTENER_RESPONSE,
				       QCOM_SCM_ARGS(2, QCOM_SCM_VAL, QCOM_SCM_VAL),
				       args, 2, res);
			break;
		case QSC_RESULT_BLOCKED_ON_LISTENER:
			/*
			 * Reentrancy phase 2: data names the busy listener,
			 * resp_type the blocked session. All our
			 * exchanges run under cmd_mutex, so the listener is
			 * free by now; continue the session.
			 */
			args[0] = res->resp_type;
			ret = qsc_call(QSC_OWNER_QSEE_OS, QSC_SVC_LISTENER,
				       qsc->smcinvoke ?
				       QSC_CMD_CONTINUE_BLOCKED_SMCI :
				       QSC_CMD_CONTINUE_BLOCKED,
				       QCOM_SCM_ARGS(1, QCOM_SCM_VAL),
				       args, 1, res);
			break;
		default:
			dev_dbg(qsc->dev, "QSEE result 0x%llx\n", res->result);
			return -EIO;
		}
		if (ret)
			return ret;
	}
	dev_err(qsc->dev, "QSEE exchange did not finish after %u round trips\n",
		trips);
	return -EIO;
}

/* --- Apps --- */

static struct qsc_app *qsc_app_find(struct qsc *qsc, const char *name)
{
	struct qsc_app *app;

	list_for_each_entry(app, &qsc->apps, node)
		if (!strcmp(app->name, name))
			return app;
	return NULL;
}

static struct qsc_app *qsc_app_find_id(struct qsc *qsc, u32 app_id)
{
	struct qsc_app *app;

	list_for_each_entry(app, &qsc->apps, node)
		if (app->app_id == app_id)
			return app;
	return NULL;
}

/* Shut down the TA @app_id, which this driver loaded. cmd_mutex held. */
static int qsc_app_shutdown(struct qsc *qsc, u32 app_id)
{
	struct qcom_scm_qseecom_raw_res res = {};
	u64 args[1];
	int ret;

	lockdep_assert_held(&qsc->cmd_mutex);

	args[0] = app_id;
	ret = qsc_call(QSC_OWNER_QSEE_OS, QSC_SVC_APP_MGR, QSC_CMD_APP_SHUTDOWN,
		       QCOM_SCM_ARGS(1, QCOM_SCM_VAL), args, 1, &res);
	if (!ret)
		ret = qsc_finish(qsc, &res);
	return ret;
}

/*
 * APP_START takes no name: QSEE takes the TA's identity from the signed
 * image and returns its app id, whatever the caller called it. So an
 * allowlisted name says nothing about the image until QSEE, asked for the
 * allowlisted TA's signed name (@signed_name), answers with the id the
 * load returned. Shut down a TA that fails this, so that nothing outside
 * app_allowlist stays loaded. cmd_mutex held.
 */
static int qsc_app_verify(struct qsc *qsc, const char *name,
			  const char *signed_name, u32 app_id)
{
	struct qsc_app *other;
	u32 named_id;
	int ret;

	lockdep_assert_held(&qsc->cmd_mutex);

	ret = qcom_scm_qseecom_app_get_id(signed_name, &named_id);
	if (!ret && named_id == app_id)
		return 0;

	if (ret)
		dev_err(qsc->dev, "TA %s: the image loaded as app id %u, but the lookup of %s failed (%d): refused\n",
			name, app_id, signed_name, ret);
	else
		dev_err(qsc->dev, "TA %s: the image loaded as app id %u, but %s is app id %u: refused\n",
			name, app_id, signed_name, named_id);

	/*
	 * QSEE answered with an app this driver already holds under another
	 * name: another client uses it, so it stays.
	 */
	other = qsc_app_find_id(qsc, app_id);
	if (other) {
		dev_err(qsc->dev, "app id %u is bound here as %s: left loaded\n",
			app_id, other->name);
		return -EPERM;
	}

	ret = qsc_app_shutdown(qsc, app_id);
	if (ret)
		dev_err(qsc->dev, "shutting down app id %u failed: %d\n",
			app_id, ret);
	else
		dev_info(qsc->dev, "shut down app id %u\n", app_id);
	return -EPERM;
}

/*
 * Bind @name, loading it from @img if QSEE doesn't know its signed name.
 * cmd_mutex held.
 */
static int qsc_app_get(struct qsc *qsc, const char *name, struct qsc_buf *img,
		       u32 mdt_len, u32 img_len, struct qsc_app **out)
{
	struct qcom_scm_qseecom_raw_res res = {};
	char signed_name[QSC_MAX_APP_NAME];
	struct qsc_app *app;
	bool ours = false;
	u32 app_id;
	u64 args[3];
	int ret;

	lockdep_assert_held(&qsc->cmd_mutex);

	app = qsc_app_find(qsc, name);
	if (app) {
		app->users++;
		*out = app;
		return 0;
	}

	qsc_app_signed_name(name, signed_name);
	ret = qcom_scm_qseecom_app_get_id(signed_name, &app_id);
	if (ret == -ENOENT && img) {
		args[0] = mdt_len;
		args[1] = img_len;
		args[2] = img->phys;
		ret = qsc_call(QSC_OWNER_QSEE_OS, QSC_SVC_APP_MGR,
			       QSC_CMD_APP_START,
			       QCOM_SCM_ARGS(3, QCOM_SCM_VAL, QCOM_SCM_VAL,
					     QCOM_SCM_VAL),
			       args, 3, &res);
		if (!ret)
			ret = qsc_finish(qsc, &res);
		if (!ret && res.resp_type != QSC_RES_APP_ID)
			ret = -EIO;
		if (ret) {
			dev_err(qsc->dev, "loading TA %s failed: %d\n", name, ret);
			return ret;
		}
		app_id = res.data;
		ret = qsc_app_verify(qsc, name, signed_name, app_id);
		if (ret)
			return ret;
		ours = true;
		dev_info(qsc->dev, "loaded TA %s (signed as %s), app id %u\n",
			 name, signed_name, app_id);
	} else if (ret) {
		return ret;
	}

	app = kzalloc_obj(*app);
	if (!app)
		return -ENOMEM;	/* a loaded TA stays loaded until reboot */
	strscpy(app->name, name, sizeof(app->name));
	app->app_id = app_id;
	app->users = 1;
	app->ours = ours;
	app->filter = qsc_cmd_filter_find(signed_name);
	list_add(&app->node, &qsc->apps);
	*out = app;
	return 0;
}

static void qsc_app_put(struct qsc *qsc, struct qsc_app *app)
{
	int ret;

	lockdep_assert_held(&qsc->cmd_mutex);

	if (--app->users)
		return;
	if (app->ours) {
		ret = qsc_app_shutdown(qsc, app->app_id);
		if (ret)
			dev_warn(qsc->dev, "unloading TA %s failed: %d\n",
				 app->name, ret);
		else
			dev_info(qsc->dev, "unloaded TA %s\n", app->name);
	}
	list_del(&app->node);
	kfree(app);
}

static int qsc_copy_name(char *dst, const char *src)
{
	size_t n = strnlen(src, QSC_MAX_APP_NAME);

	if (!n || n == QSC_MAX_APP_NAME)
		return -EINVAL;
	memcpy(dst, src, n);
	dst[n] = '\0';
	return 0;
}

static int qsc_load_app(struct qsc_client *c, void __user *uarg)
{
	struct qsc *qsc = c->qsc;
	char name[QSC_MAX_APP_NAME];
	struct qsc_load_img_req req;
	struct dma_buf *dmabuf;
	struct qsc_buf *img;
	struct qsc_app *app;
	int ret;

	if (copy_from_user(&req, uarg, sizeof(req)))
		return -EFAULT;
	ret = qsc_copy_name(name, req.img_name);
	if (ret)
		return ret;
	if (c->app || c->listener)
		return -EBUSY;
	if (!qsc_app_allowed(name)) {
		dev_warn(qsc->dev, "TA %s is not in app_allowlist: refused\n", name);
		return -EPERM;
	}

	dmabuf = qsc_dmabuf_get(qsc, req.ifd_data_fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);
	img = dmabuf->priv;
	/* img_len is the whole image, the .mdt included. */
	if (!req.mdt_len || req.mdt_len > req.img_len || req.img_len > img->len) {
		dev_warn(qsc->dev, "TA %s: mdt %u, image %u in a buffer of %zu: refused\n",
			 name, req.mdt_len, req.img_len, img->len);
		dma_buf_put(dmabuf);
		return -EINVAL;
	}

	mutex_lock(&qsc->cmd_mutex);
	ret = qsc_app_get(qsc, name, img, req.mdt_len, req.img_len, &app);
	mutex_unlock(&qsc->cmd_mutex);
	dma_buf_put(dmabuf);
	if (ret)
		return ret;

	c->app = app;
	req.app_id = app->app_id;
	if (copy_to_user(uarg, &req, sizeof(req)))
		return -EFAULT;	/* bound; UNLOAD or close releases it */
	return 0;
}

static void qsc_unbind_app(struct qsc_client *c)
{
	if (!c->app)
		return;
	mutex_lock(&c->qsc->cmd_mutex);
	qsc_app_put(c->qsc, c->app);
	mutex_unlock(&c->qsc->cmd_mutex);
	c->app = NULL;
}

/*
 * libQSEEComAPI reads -EEXIST as "already loaded" and 0 as "not loaded".
 * A TA outside app_allowlist is reported as not loaded and not bound.
 */
static int qsc_app_loaded_query(struct qsc_client *c, void __user *uarg)
{
	struct qsc *qsc = c->qsc;
	struct qsc_app_load_query q;
	char name[QSC_MAX_APP_NAME];
	struct qsc_app *app;
	int ret;

	if (copy_from_user(&q, uarg, sizeof(q)))
		return -EFAULT;
	ret = qsc_copy_name(name, q.app_name);
	if (ret)
		return ret;
	if (!qsc_app_allowed(name)) {
		dev_warn(qsc->dev, "query for TA %s, not in app_allowlist\n", name);
		return 0;
	}
	if (c->app || c->listener)
		return -EBUSY;

	mutex_lock(&qsc->cmd_mutex);
	ret = qsc_app_get(qsc, name, NULL, 0, 0, &app);
	mutex_unlock(&qsc->cmd_mutex);
	if (ret == -ENOENT)
		return 0;
	if (ret)
		return ret;

	c->app = app;
	q.app_id = app->app_id;
	if (copy_to_user(uarg, &q, sizeof(q)))
		return -EFAULT;
	return -EEXIST;
}

/* --- Commands --- */

/* Give back the buffers of qsc_lend_fds(), and take their addresses out again. */
static void qsc_return_fds(void *req, const struct qsc_ion_fd_info *ifd,
			   struct dma_buf **lent)
{
	unsigned int i;

	for (i = 0; i < QSC_MAX_ION_FD; i++) {
		if (!lent[i])
			continue;
		memset(req + ifd[i].cmd_buf_offset, 0, sizeof(u64));
		dma_buf_put(lent[i]);
		lent[i] = NULL;
	}
}

/*
 * Write the physical address of each fd's buffer into the request at its offset.
 * The reference in @lent keeps a buffer alive while QSEE uses it, even if the
 * client closes the fd.
 */
static int qsc_lend_fds(struct qsc *qsc, void *req, u32 len,
			const struct qsc_ion_fd_info *ifd, struct dma_buf **lent)
{
	struct dma_buf *dmabuf;
	unsigned int i;
	u64 phys;
	int ret;

	for (i = 0; i < QSC_MAX_ION_FD; i++) {
		if (ifd[i].fd <= 0)
			continue;
		if (len < sizeof(phys) ||
		    ifd[i].cmd_buf_offset > len - sizeof(phys)) {
			ret = -EINVAL;
			goto err;
		}
		dmabuf = qsc_dmabuf_get(qsc, ifd[i].fd);
		if (IS_ERR(dmabuf)) {
			ret = PTR_ERR(dmabuf);
			goto err;
		}
		lent[i] = dmabuf;
		phys = ((struct qsc_buf *)dmabuf->priv)->phys;
		memcpy(req + ifd[i].cmd_buf_offset, &phys, sizeof(phys));
	}
	return 0;

err:
	qsc_return_fds(req, ifd, lent);
	return ret;
}

/*
 * Copy a request to an app with a command filter into memory of our own and
 * check it there: the client could change its own buffer after the check.
 * The answer goes on the next page. cmd_mutex held.
 */
static int qsc_bounce_request(struct qsc_client *c, const void *req,
			      u32 req_len, u32 rsp_len, size_t *rsp_off)
{
	struct qsc *qsc = c->qsc;
	u32 cmd;

	if (req_len < sizeof(cmd) || req_len > QSC_MAX_BOUNCE / 2 ||
	    rsp_len > QSC_MAX_BOUNCE / 2)
		return -EINVAL;
	if (!c->bounce) {
		struct qsc_buf *buf = qsc_buf_alloc(qsc, QSC_MAX_BOUNCE, 0);

		if (IS_ERR(buf))
			return PTR_ERR(buf);
		c->bounce = buf;
	}
	memcpy(c->bounce->kva, req, req_len);
	memcpy(&cmd, c->bounce->kva, sizeof(cmd));
	if (!qsc_cmd_allowed(c->app->filter, c->bounce->kva, req_len)) {
		dev_warn_ratelimited(qsc->dev, "TA %s: command 0x%x refused (%s)\n",
				     c->app->name, cmd, current->comm);
		memset(c->bounce->kva, 0, req_len);
		return -EPERM;
	}
	*rsp_off = PAGE_ALIGN(req_len);
	return 0;
}

static int qsc_send(struct qsc_client *c, u64 ureq, u32 req_len, u64 ursp,
		    u32 rsp_len, const struct qsc_ion_fd_info *ifd)
{
	struct dma_buf *lent[QSC_MAX_ION_FD] = {};
	struct qcom_scm_qseecom_raw_res res = {};
	phys_addr_t req_phys, rsp_phys;
	struct qsc *qsc = c->qsc;
	long req_off, rsp_off;
	size_t bounce_rsp = 0;
	void *req_kva;
	bool bounced;
	u64 args[5];
	int ret;

	if (!c->app)
		return -EINVAL;
	req_off = qsc_sb_offset(&c->sb, ureq, req_len);
	rsp_off = qsc_sb_offset(&c->sb, ursp, rsp_len);
	if (req_off < 0 || rsp_off < 0)
		return -EINVAL;
	req_kva = c->sb.buf->kva + req_off;
	req_phys = c->sb.buf->phys + req_off;
	rsp_phys = c->sb.buf->phys + rsp_off;
	bounced = c->app->filter;
	/* None of the allowed commands takes buffers by reference. */
	if (bounced && ifd)
		return -EPERM;

	mutex_lock(&qsc->cmd_mutex);
	if (bounced) {
		ret = qsc_bounce_request(c, req_kva, req_len, rsp_len,
					 &bounce_rsp);
		if (ret)
			goto out;
		req_phys = c->bounce->phys;
		rsp_phys = c->bounce->phys + bounce_rsp;
		memcpy(c->bounce->kva + bounce_rsp, c->sb.buf->kva + rsp_off,
		       rsp_len);
	}
	if (ifd) {
		ret = qsc_lend_fds(qsc, req_kva, req_len, ifd, lent);
		if (ret)
			goto out;
	}

	args[0] = c->app->app_id;
	args[1] = req_phys;
	args[2] = req_len;
	args[3] = rsp_phys;
	args[4] = rsp_len;
	/* The same call as mainline's app send */
	ret = qsc_call(QSC_OWNER_TZ_APPS, QSC_SVC_APP_ID_PLACEHOLDER,
		       QSC_CMD_APP_SEND,
		       QCOM_SCM_ARGS(5, QCOM_SCM_VAL, QCOM_SCM_RW, QCOM_SCM_VAL,
				     QCOM_SCM_RW, QCOM_SCM_VAL),
		       args, 5, &res);
	if (!ret)
		ret = qsc_finish(qsc, &res);

	if (bounced) {
		if (!ret)
			memcpy(c->sb.buf->kva + rsp_off,
			       c->bounce->kva + bounce_rsp, rsp_len);
		/* Requests and answers can hold keys and PINs. */
		memset(c->bounce->kva, 0, QSC_MAX_BOUNCE);
	}
	if (ifd)
		qsc_return_fds(req_kva, ifd, lent);
out:
	mutex_unlock(&qsc->cmd_mutex);
	return ret;
}

static int qsc_send_cmd(struct qsc_client *c, void __user *uarg)
{
	struct qsc_send_cmd_req req;

	if (copy_from_user(&req, uarg, sizeof(req)))
		return -EFAULT;
	return qsc_send(c, req.cmd_req_buf, req.cmd_req_len, req.resp_buf,
			req.resp_len, NULL);
}

static int qsc_send_modfd_cmd(struct qsc_client *c, void __user *uarg)
{
	struct qsc_send_modfd_cmd_req req;

	if (copy_from_user(&req, uarg, sizeof(req)))
		return -EFAULT;
	return qsc_send(c, req.cmd_req_buf, req.cmd_req_len, req.resp_buf,
			req.resp_len, req.ifd_data);
}

static int qsc_set_mem_param(struct qsc_client *c, void __user *uarg)
{
	struct qsc_set_sb_mem_param_req req;
	struct qsc_sb sb = {};
	int ret;

	if (copy_from_user(&req, uarg, sizeof(req)))
		return -EFAULT;
	if (c->listener)
		return -EBUSY;
	ret = qsc_sb_set(c->qsc, &sb, req.ifd_data_fd, req.virt_sb_base,
			 req.sb_len);
	if (ret)
		return ret;
	qsc_sb_clear(&c->sb);
	c->sb = sb;
	return 0;
}

/* --- Listeners --- */

static int qsc_register_listener(struct qsc_client *c, void __user *uarg)
{
	struct qsc_register_listener_req req;
	struct qsc *qsc = c->qsc;
	struct qsc_listener *l, *other;
	int ret;

	if (copy_from_user(&req, uarg, sizeof(req)))
		return -EFAULT;
	if (c->app || c->listener)
		return -EBUSY;
	if (!qsc_listener_allowed(req.listener_id)) {
		dev_warn(qsc->dev, "listener 0x%x refused (%s)\n", req.listener_id,
			 req.listener_id == QSC_LISTENER_RPMB ?
			 "RPMB is the kernel's" : "not in listener_allowlist");
		return -EPERM;
	}

	l = kzalloc_obj(*l);
	if (!l)
		return -ENOMEM;
	kref_init(&l->ref);
	l->qsc = qsc;
	l->id = req.listener_id;
	init_waitqueue_head(&l->rcv_wq);
	init_waitqueue_head(&l->rsp_wq);
	ret = qsc_sb_set(qsc, &l->sb, req.ifd_data_fd, req.virt_sb_base,
			 req.sb_size);
	if (ret) {
		dev_warn(qsc->dev, "listener 0x%x: shared buffer refused: %d\n",
			 req.listener_id, ret);
		kfree(l);
		return ret;
	}

	mutex_lock(&qsc->cmd_mutex);
	other = qsc_listener_find(qsc, l->id);
	if (other) {
		qsc_listener_put(other);
		ret = -EEXIST;
		goto err;
	}
	/*
	 * QSEE only takes whole pages. The dma-buf has whole pages, so the rounded
	 * length stays inside it.
	 */
	ret = qsc_listener_start(qsc, l->id, l->sb.buf->phys,
				 min_t(size_t, PAGE_ALIGN(l->sb.len),
				       l->sb.buf->len));
	if (ret)
		goto err;

	spin_lock(&qsc->lock);
	list_add(&l->node, &qsc->listeners);
	c->listener = l;
	spin_unlock(&qsc->lock);
	mutex_unlock(&qsc->cmd_mutex);

	dev_info(qsc->dev, "listener 0x%x registered\n", l->id);
	return 0;

err:
	mutex_unlock(&qsc->cmd_mutex);
	qsc_listener_put(l);
	return ret;
}

static void qsc_unregister_listener(struct qsc_client *c)
{
	struct qcom_scm_qseecom_raw_res res = {};
	struct qsc_listener *l = c->listener;
	struct qsc *qsc = c->qsc;
	u64 args[1];
	int ret;

	if (!l)
		return;

	/* Wake a waiting request first: it answers TZ with a failure. */
	spin_lock(&qsc->lock);
	l->aborted = true;
	spin_unlock(&qsc->lock);
	wake_up_interruptible(&l->rcv_wq);
	wake_up_interruptible(&l->rsp_wq);

	mutex_lock(&qsc->cmd_mutex);
	spin_lock(&qsc->lock);
	list_del(&l->node);
	c->listener = NULL;
	spin_unlock(&qsc->lock);
	args[0] = l->id;
	ret = qsc_call(QSC_OWNER_QSEE_OS, QSC_SVC_LISTENER,
		       QSC_CMD_LISTENER_DEREGISTER,
		       QCOM_SCM_ARGS(1, QCOM_SCM_VAL), args, 1, &res);
	if (ret || (u32)res.result != QSC_RESULT_SUCCESS) {
		/*
		 * QSEE may still hold the buffer as this listener's and write
		 * into it. Keep the listener, and with it its reference to the
		 * buffer's dma-buf, until reboot: the client's reference moves
		 * to qsc->kept and is never dropped, so the pages never go back
		 * to the pool. The dma-buf holds a reference to this module
		 * (dma_buf_export() takes one for its exporter), so the module
		 * can't be unloaded, nor the pool destroyed, while it is kept;
		 * unbinding the device is suppressed.
		 */
		list_add(&l->node, &qsc->kept);
		mutex_unlock(&qsc->cmd_mutex);
		dev_err(qsc->dev, "listener 0x%x: deregister failed (%d, QSEE result 0x%llx): its buffer (%zu bytes at %pa) is kept until reboot\n",
			l->id, ret, res.result, l->sb.buf->len, &l->sb.buf->phys);
		return;
	}
	mutex_unlock(&qsc->cmd_mutex);
	dev_info(qsc->dev, "listener 0x%x unregistered\n", l->id);

	qsc_listener_put(l);
}

/* A reference to the client's listener, without the client lock. */
static struct qsc_listener *qsc_client_listener(struct qsc_client *c)
{
	struct qsc_listener *l;

	spin_lock(&c->qsc->lock);
	l = READ_ONCE(c->listener);
	if (l)
		kref_get(&l->ref);
	spin_unlock(&c->qsc->lock);
	return l;
}

static int qsc_receive_req(struct qsc_client *c)
{
	struct qsc_listener *l = qsc_client_listener(c);
	struct qsc *qsc = c->qsc;
	int ret;

	if (!l)
		return -EINVAL;
	ret = wait_event_interruptible(l->rcv_wq,
				       READ_ONCE(l->state) == QSC_L_PENDING ||
				       READ_ONCE(l->aborted));
	if (!ret) {
		spin_lock(&qsc->lock);
		if (l->aborted)
			ret = -ENODEV;
		else if (l->state == QSC_L_PENDING)
			l->state = QSC_L_SERVING;
		else
			ret = -EAGAIN;
		spin_unlock(&qsc->lock);
	}
	qsc_listener_put(l);
	return ret;
}

static int qsc_send_resp(struct qsc_client *c)
{
	struct qsc_listener *l = qsc_client_listener(c);
	struct qsc *qsc = c->qsc;
	int ret = 0;

	if (!l)
		return -EINVAL;

	spin_lock(&qsc->lock);
	if (l->state == QSC_L_SERVING)
		l->state = QSC_L_DONE;
	else
		ret = -EINVAL;	/* nothing asked, or the request timed out */
	spin_unlock(&qsc->lock);
	if (!ret)
		wake_up_interruptible(&l->rsp_wq);
	qsc_listener_put(l);
	return ret;
}

/* --- File operations --- */

static int qsc_open(struct inode *inode, struct file *file)
{
	struct qsc *qsc = container_of(file->private_data, struct qsc, misc);
	struct qsc_client *c;

	c = kzalloc_obj(*c);
	if (!c)
		return -ENOMEM;
	c->qsc = qsc;
	mutex_init(&c->lock);
	file->private_data = c;
	return 0;
}

static int qsc_release(struct inode *inode, struct file *file)
{
	struct qsc_client *c = file->private_data;

	qsc_unregister_listener(c);
	qsc_unbind_app(c);
	qsc_sb_clear(&c->sb);
	if (c->bounce)
		qsc_buf_free(c->bounce);
	mutex_destroy(&c->lock);
	kfree(c);
	return 0;
}

static long qsc_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct qsc_client *c = file->private_data;
	void __user *uarg = (void __user *)arg;
	u32 version;
	long ret;

	/* These wait for TZ or answer it; they must not take the client lock. */
	switch (cmd) {
	case QSC_IOCTL_RECEIVE_REQ:
		return qsc_receive_req(c);
	case QSC_IOCTL_SEND_RESP_REQ:
		return qsc_send_resp(c);
	case QSC_IOCTL_GET_QSEOS_VERSION_REQ:
		/*
		 * The library expects the vendor driver's number here, not QSEE's
		 * own. With anything but this one it hands listeners empty requests.
		 */
		ret = qcom_scm_qseecom_get_version(&version);
		if (ret)
			return ret;
		return put_user(QSC_QSEOS_VERSION_14, (__u32 __user *)uarg);
	case QSC_IOCTL_PERF_ENABLE_REQ:
	case QSC_IOCTL_PERF_DISABLE_REQ:
	case QSC_IOCTL_SET_BUS_SCALING_REQ:
		return 0;	/* no crypto clock or bus votes here */
	}

	mutex_lock(&c->lock);
	switch (cmd) {
	case QSC_IOCTL_SEND_CMD_REQ:
		ret = qsc_send_cmd(c, uarg);
		break;
	case QSC_IOCTL_SEND_MODFD_CMD_64_REQ:
		ret = qsc_send_modfd_cmd(c, uarg);
		break;
	case QSC_IOCTL_REGISTER_LISTENER_REQ:
		ret = qsc_register_listener(c, uarg);
		break;
	case QSC_IOCTL_UNREGISTER_LISTENER_REQ:
		ret = c->listener ? 0 : -EINVAL;
		qsc_unregister_listener(c);
		break;
	case QSC_IOCTL_LOAD_APP_REQ:
		ret = qsc_load_app(c, uarg);
		break;
	case QSC_IOCTL_UNLOAD_APP_REQ:
		ret = c->app ? 0 : -EINVAL;
		qsc_unbind_app(c);
		break;
	case QSC_IOCTL_APP_LOADED_QUERY_REQ:
		ret = qsc_app_loaded_query(c, uarg);
		break;
	case QSC_IOCTL_SET_MEM_PARAM_REQ:
		ret = qsc_set_mem_param(c, uarg);
		break;
	default:
		dev_info_ratelimited(c->qsc->dev,
				     "unsupported ioctl type 0x%x nr %u (%s)\n",
				     _IOC_TYPE(cmd), _IOC_NR(cmd), current->comm);
		ret = -ENOTTY;
		break;
	}
	mutex_unlock(&c->lock);
	return ret;
}

static const struct file_operations qsc_fops = {
	.owner = THIS_MODULE,
	.open = qsc_open,
	.release = qsc_release,
	/* No compat_ioctl: the layouts are those of 64-bit userspace. */
	.unlocked_ioctl = qsc_ioctl,
};

/* --- Platform device --- */

static void qsc_misc_deregister(void *data)
{
	misc_deregister(data);
}

static int qsc_probe(struct platform_device *pdev)
{
	struct dma_heap_export_info exp = { .ops = &qsc_heap_ops };
	static const char * const heaps[] = { "qcom,qseecom", QSC_TA_HEAP };
	struct device *dev = &pdev->dev;
	struct dma_heap *heap;
	unsigned int i;
	struct qsc *qsc;
	u32 version;
	int ret;

	if (!qcom_scm_is_available())
		return -EPROBE_DEFER;

	ret = qcom_scm_qseecom_get_version(&version);
	if (ret)
		return dev_err_probe(dev, ret, "no QSEECOM in this firmware\n");

	qsc = devm_kzalloc(dev, sizeof(*qsc), GFP_KERNEL);
	if (!qsc)
		return -ENOMEM;
	qsc->dev = dev;
	mutex_init(&qsc->cmd_mutex);
	spin_lock_init(&qsc->lock);
	INIT_LIST_HEAD(&qsc->apps);
	INIT_LIST_HEAD(&qsc->listeners);
	INIT_LIST_HEAD(&qsc->kept);

	/* QSEE takes the addresses of images and shared buffers below 4 GiB. */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	ret = devm_of_reserved_mem_device_init(dev);
	if (ret)
		return dev_err_probe(dev, ret, "no memory-region\n");

	qsc->misc.minor = MISC_DYNAMIC_MINOR;
	qsc->misc.name = "qseecom";
	qsc->misc.mode = 0600;
	qsc->misc.fops = &qsc_fops;
	qsc->misc.parent = dev;
	ret = misc_register(&qsc->misc);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, qsc_misc_deregister, &qsc->misc);
	if (ret)
		return ret;

	if (rpmb_read) {
		ret = qsc_rpmb_start(qsc);
		if (ret)
			dev_err(dev, "no RPMB: %d\n", ret);
	}

	/* Last, as heaps can't be removed again. */
	exp.priv = qsc;
	for (i = 0; i < ARRAY_SIZE(heaps); i++) {
		exp.name = heaps[i];
		heap = dma_heap_add(&exp);
		if (IS_ERR(heap)) {
			dev_err(dev, "heap %s failed: %pe\n", heaps[i], heap);
			break;	/* those that exist keep qsc in use */
		}
	}

	dev_info(dev, "QSEECOM 0x%x; apps \"%s\" (signed names \"%s\"), listeners \"%s\"%s%s\n",
		 version, app_allowlist ?: "",
		 app_signed_names ?: "", listener_allowlist ?: "",
		 qsc->rpmb ? ", RPMB reads" : "",
		 qsc->rpmb && qsc->rpmb->may_write ? " and writes" : "");
	return 0;
}

static const struct of_device_id qsc_of_match[] = {
	{ .compatible = "omamobile,qseecom-compat" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, qsc_of_match);

static struct platform_driver qsc_driver = {
	.probe = qsc_probe,
	.driver = {
		.name = "qcom-qseecom-compat",
		.of_match_table = qsc_of_match,
		/* Open files and exported dma-bufs outlive an unbind. */
		.suppress_bind_attrs = true,
	},
};

/* No module_exit(): the heaps stay until reboot, so the module has to. */
static int __init qsc_init(void)
{
	return platform_driver_register(&qsc_driver);
}
module_init(qsc_init);

MODULE_DESCRIPTION("/dev/qseecom for Android's vendor services");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
MODULE_IMPORT_NS("DMA_BUF_HEAP");
