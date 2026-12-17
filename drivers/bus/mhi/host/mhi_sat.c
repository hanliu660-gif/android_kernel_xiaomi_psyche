// SPDX-License-Identifier: GPL-2.0-only
/* SM8250 ADSP satellite controller for the external SDX55M. */
#include <linux/dma-mapping.h>
#include <linux/ioport.h>
#include <linux/mhi.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/pci.h>
#include <linux/rpmsg.h>
#include <linux/sizes.h>
#include "internal.h"

#define SAT_CMD		0xc
#define SAT_EVENT	0xe
#define SAT_COMPLETE	0x21
#define SAT_MAP		0x65
#define SAT_CONTEXT	0x64
#define SAT_ER		4
#define SAT_ID		0x03062010

struct sat_header {
	__le16 major, minor, msg, seq, reply, size;
	__le32 device;
	u8 reserved[8];
};

struct sat_packet {
	struct sat_header hdr;
	struct mhi_ring_element elem[];
};

struct sat_request {
	struct work_struct work;
	unsigned int generation;
	struct sat_packet packet;
};

struct sat_mapping {
	struct list_head node;
	dma_addr_t iova;
	u32 size;
};

static_assert(sizeof(struct sat_header) == 24);
static_assert(sizeof(struct mhi_ring_element) == 16);
static_assert(sizeof(struct mhi_chan_ctxt) == 44);
static_assert(sizeof(struct mhi_event_ctxt) == 44);
static_assert(offsetof(struct mhi_chan_ctxt, chtype) == 4);
static_assert(offsetof(struct mhi_event_ctxt, ertype) == 4);
static_assert(offsetof(struct mhi_chan_ctxt, rbase) == 12);
static_assert(offsetof(struct mhi_event_ctxt, rbase) == 12);
static_assert(offsetof(struct mhi_chan_ctxt, rlen) == 20);
static_assert(offsetof(struct mhi_event_ctxt, rlen) == 20);

static const u8 channel_ids[] = { 50, 51, 70, 71 };

/* One ADSP edge and one PCIe2 function on psyche. Serialize both buses
 * with the workers. RX cannot sleep and completes teardown independently.
 */
static DEFINE_MUTEX(sat_lock);
static LIST_HEAD(mappings);
static DECLARE_COMPLETION(ack);
static struct workqueue_struct *sat_wq;
static struct {
	struct rpmsg_device *rpdev;
	struct mhi_controller *ctrl;
	struct mhi_device *dev[ARRAY_SIZE(channel_ids)];
	unsigned long started, configured;
	unsigned int generation;
	u16 seq, pending;
	bool connected, failed;
} sat;

static u16 next_seq(void)
{
	if (++sat.seq == U16_MAX)
		sat.seq = 1;
	return sat.seq;
}

static void sat_init_header(struct sat_header *hdr, u16 msg, u16 seq, u16 reply, int size)
{
	*hdr = (struct sat_header) {
		.major = cpu_to_le16(1), .msg = cpu_to_le16(msg),
		.seq = cpu_to_le16(seq), .reply = cpu_to_le16(reply),
		.size = cpu_to_le16(size), .device = cpu_to_le32(SAT_ID),
	};
}

static int sat_send(struct sat_header *hdr, u16 msg, u16 seq, u16 reply, int size)
{
	int ret;

	sat_init_header(hdr, msg, seq, reply, size);
	ret = rpmsg_send(sat.rpdev->ept, hdr, sizeof(*hdr) + size);
	if (ret)
		dev_err(&sat.rpdev->dev, "satellite send failed: %d\n", ret);
	return ret;
}

static void sat_connect(struct work_struct *work)
{
	struct {
		struct sat_header hdr;
		struct mhi_ring_element e[3];
	} hello = {};
	int i;

	static_assert(sizeof(hello) == 72);
	guard(mutex)(&sat_lock);
	if (!sat.rpdev || sat.connected || sat.failed)
		return;
	for (i = 0; i < ARRAY_SIZE(sat.dev); i++)
		if (!sat.dev[i])
			return;

	hello.e[0].ptr = cpu_to_le64(pci_resource_start(to_pci_dev(sat.ctrl->cntrl_dev), 0));
	hello.e[0].dword[0] = cpu_to_le32((SAT_ER << 16) | 1);
	hello.e[0].dword[1] = cpu_to_le32(0x6e0000);
	hello.e[1].dword[0] = cpu_to_le32(MHI_STATE_M0 << 24);
	hello.e[1].dword[1] = cpu_to_le32(0x200000);
	hello.e[2].dword[0] = cpu_to_le32(MHI_EE_AMSS << 24);
	hello.e[2].dword[1] = cpu_to_le32(0x400000);
	sat.connected = !sat_send(&hello.hdr, SAT_EVENT, next_seq(), U16_MAX, sizeof(hello.e));
	if (sat.connected)
		dev_info(&sat.rpdev->dev, "SDX55M HELLO sent, ER 4\n");
}
static DECLARE_WORK(connect_work, sat_connect);

static int sat_map(u64 phys, u32 size, u64 *result)
{
	struct device *dev = sat.ctrl->cntrl_dev;
	struct sat_mapping *map;

	*result = U64_MAX;
	/* Never grant the modem DMA access to Linux System RAM. */
	if (!device_iommu_mapped(dev) || !size || size > SZ_64M ||
	    phys + size < phys ||
	    region_intersects(phys, size, IORESOURCE_SYSTEM_RAM,
			      IORES_DESC_NONE) != REGION_DISJOINT) {
		dev_warn_ratelimited(&sat.rpdev->dev,
				     "SAT_MAP reject phys=%#llx size=%#x iommu=%d\n",
				     phys, size, device_iommu_mapped(dev));
		return -EINVAL;
	}
	map = kmalloc_obj(*map, GFP_KERNEL);
	if (!map)
		return -ENOMEM;
	map->iova = dma_map_resource(dev, phys, size, DMA_BIDIRECTIONAL, 0);
	if (dma_mapping_error(dev, map->iova)) {
		dev_warn_ratelimited(&sat.rpdev->dev,
				     "SAT_MAP dma_map_resource failed phys=%#llx size=%#x\n",
				     phys, size);
		kfree(map);
		return -EIO;
	}
	if (map->iova < sat.ctrl->iova_start || map->iova + size - 1 > sat.ctrl->iova_stop) {
		dev_warn_ratelimited(&sat.rpdev->dev,
				     "SAT_MAP iova out of range phys=%#llx size=%#x iova=%pad\n",
				     phys, size, &map->iova);
		dma_unmap_resource(dev, map->iova, size, DMA_BIDIRECTIONAL, 0);
		kfree(map);
		return -ERANGE;
	}
	map->size = size;
	list_add(&map->node, &mappings);
	*result = map->iova;
	dev_info(&sat.rpdev->dev, "SAT_MAP phys=%#llx size=%#x -> iova=%pad\n",
		 phys, size, &map->iova);
	return 0;
}

static int sat_context(bool event, u8 id, u64 base, u32 len)
{
	struct mhi_ctxt *ctxt = sat.ctrl->mhi_ctxt;
	struct sat_mapping *map;
	bool mapped = false;

	if (!ctxt || !len)
		return -EINVAL;
	list_for_each_entry(map, &mappings, node) {
		if (len <= map->size && base >= map->iova &&
		    base - map->iova <= map->size - len) {
			mapped = true;
			break;
		}
	}
	if (!mapped)
		return -EINVAL;

	if (event) {
		struct mhi_event_ctxt *ec;

		if (id != SAT_ER || sat.started || !sat.ctrl->mhi_event[id].offload_ev)
			return -EINVAL;
		ec = &ctxt->er_ctxt[id];
		*ec = (struct mhi_event_ctxt) {
			.ertype = cpu_to_le32(10),
			.rbase = cpu_to_le64(base), .rlen = cpu_to_le64(len),
		};
	} else {
		struct mhi_chan_ctxt *cc = &ctxt->chan_ctxt[id];

		*cc = (struct mhi_chan_ctxt) {
			.chtype = cpu_to_le32(10),
			.rbase = cpu_to_le64(base), .rlen = cpu_to_le64(len),
		};
	}
	dma_wmb();
	dev_info(&sat.rpdev->dev, "SAT_CTXT %s=%u base=%#llx len=%#x\n",
		 event ? "er" : "ch", id, base, len);
	return 0;
}

static int sat_execute(struct mhi_ring_element *e, u64 *result)
{
	u32 dw = le32_to_cpu(e->dword[1]);
	u32 len = le32_to_cpu(e->dword[0]);
	u64 ptr = le64_to_cpu(e->ptr);
	u8 type = dw >> 16, id = dw >> 24;
	int i, ret;

	if (type == SAT_MAP)
		return sat_map(ptr, len, result);
	if (type == SAT_CONTEXT && (dw & 1))
		return sat_context(true, id, ptr, len);
	for (i = 0; i < ARRAY_SIZE(channel_ids); i++)
		if (id == channel_ids[i])
			break;
	if (i == ARRAY_SIZE(channel_ids))
		return -EINVAL;

	switch (type) {
	case SAT_CONTEXT:
		if (sat.started & BIT(i))
			return -EBUSY;
		ret = sat_context(false, id, ptr, len);
		if (!ret)
			sat.configured |= BIT(i);
		return ret;
	case MHI_CMD_START_CHAN:
		if (sat.started & BIT(i))
			return 0;
		if (!(sat.configured & BIT(i)))
			return -EINVAL;
		ret = mhi_prepare_for_transfer(sat.dev[i]);
		if (!ret) {
			sat.started |= BIT(i);
			dev_info(&sat.rpdev->dev, "SAT_START ch=%u ok\n", id);
		}
		return ret;
	case MHI_CMD_RESET_CHAN:
		if (sat.started & BIT(i))
			mhi_unprepare_from_transfer(sat.dev[i]);
		sat.started &= ~BIT(i);
		return 0;
	default:
		return -EINVAL;
	}
}

static void sat_process(struct work_struct *work)
{
	struct sat_request *req = container_of(work, struct sat_request, work);
	struct sat_packet *pkt = &req->packet;
	int size = le16_to_cpu(pkt->hdr.size);
	int i, ret;

	guard(mutex)(&sat_lock);
	if (!sat.connected || sat.failed || req->generation != sat.generation)
		goto out;
	for (i = 0; i < size / sizeof(*pkt->elem); i++) {
		struct mhi_ring_element *e = &pkt->elem[i];
		u64 result = 0;

		ret = sat_execute(e, &result);
		if (ret)
			dev_warn_ratelimited(&sat.rpdev->dev, "command %#x: %d\n",
					     le32_to_cpu(e->dword[1]), ret);
		e->ptr = cpu_to_le64(result);
		e->dword[0] = cpu_to_le32(ret ? 0 : BIT(24));
		e->dword[1] = cpu_to_le32(SAT_COMPLETE << 16);
	}
	sat_send(&pkt->hdr, SAT_EVENT, next_seq(), le16_to_cpu(pkt->hdr.seq), size);
out:
	kfree(req);
}

static int sat_rx(struct rpmsg_device *rpdev, void *data, int len, void *priv, u32 src)
{
	struct sat_packet *pkt = data;
	struct sat_request *req;
	unsigned int generation = READ_ONCE(sat.generation);

	if (rpdev != READ_ONCE(sat.rpdev))
		return 0;
	if (len < (int)struct_size(pkt, elem, 1) ||
	    pkt->hdr.major != cpu_to_le16(1) || pkt->hdr.device != cpu_to_le32(SAT_ID) ||
	    le16_to_cpu(pkt->hdr.size) + sizeof(pkt->hdr) != len ||
	    le16_to_cpu(pkt->hdr.size) % sizeof(*pkt->elem))
		return -EINVAL;

	if (pkt->hdr.msg == cpu_to_le16(SAT_EVENT)) {
		u16 seq = READ_ONCE(sat.pending);

		if (seq && le16_to_cpu(pkt->hdr.reply) == seq &&
		    (u8)(le32_to_cpu(pkt->elem[0].dword[1]) >> 16) == SAT_COMPLETE &&
		    le32_to_cpu(pkt->elem[0].dword[0]) >> 24 == 1)
			complete(&ack);
		return 0;
	}
	if (pkt->hdr.msg != cpu_to_le16(SAT_CMD))
		return -EINVAL;
	req = kmalloc(offsetof(struct sat_request, packet) + len, GFP_ATOMIC);
	if (!req)
		return -ENOMEM;
	INIT_WORK(&req->work, sat_process);
	req->generation = generation;
	memcpy(&req->packet, data, len);
	queue_work(sat_wq, &req->work);
	return 0;
}

static void sat_error(struct work_struct *work)
{
	struct {
		struct sat_header hdr;
		struct mhi_ring_element e;
	} pkt = {};

	static_assert(sizeof(pkt) == 40);
	guard(mutex)(&sat_lock);
	if (system_state > SYSTEM_RUNNING || !sat.rpdev || !sat.connected || sat.failed)
		return;
	sat.failed = true;
	pkt.e.dword[0] = cpu_to_le32(0xff000000);
	pkt.e.dword[1] = cpu_to_le32(0x200000);
	sat_init_header(&pkt.hdr, SAT_EVENT, next_seq(), U16_MAX, sizeof(pkt.e));
	rpmsg_trysend(sat.rpdev->ept, &pkt, sizeof(pkt));
}
static DECLARE_WORK(error_work, sat_error);

static int sat_fatal_notify(struct notifier_block *nb, unsigned long event, void *ctrl)
{
	if (ctrl == READ_ONCE(sat.ctrl))
		queue_work(sat_wq, &error_work);
	return NOTIFY_OK;
}

static struct notifier_block sat_fatal_nb = {
	.notifier_call = sat_fatal_notify,
};

static void sat_status(struct mhi_device *dev, enum mhi_callback reason)
{
	if (reason == MHI_CB_FATAL_ERROR)
		mhi_sat_fatal(dev->mhi_cntrl);
}

static void sat_disconnect(bool modem)
{
	struct sat_mapping *map, *tmp;
	int i;

	if (modem && sat.connected && sat.rpdev && system_state <= SYSTEM_RUNNING &&
	    sat.ctrl && !MHI_PM_IN_FATAL_STATE(READ_ONCE(sat.ctrl->pm_state))) {
		struct {
			struct sat_header hdr;
			struct mhi_ring_element e;
		} pkt = {};
		u32 timeout = min_t(u32, sat.ctrl->timeout_ms, 1000);
		u16 seq = next_seq();

		reinit_completion(&ack);
		WRITE_ONCE(sat.pending, seq);
		pkt.e.dword[1] = cpu_to_le32(0xff0000);
		sat_init_header(&pkt.hdr, SAT_CMD, seq, U16_MAX, sizeof(pkt.e));
		if (!rpmsg_trysend(sat.rpdev->ept, &pkt, sizeof(pkt)) &&
		    !wait_for_completion_timeout(&ack, msecs_to_jiffies(timeout)))
			dev_warn(&sat.rpdev->dev, "SYS_ERR_CMD timeout\n");
		WRITE_ONCE(sat.pending, 0);
	}
	sat.connected = false;
	sat.failed = false;
	WRITE_ONCE(sat.generation, sat.generation + 1);
	for_each_set_bit(i, &sat.started, ARRAY_SIZE(sat.dev))
		mhi_unprepare_from_transfer(sat.dev[i]);
	sat.started = 0;
	sat.configured = 0;
	list_for_each_entry_safe(map, tmp, &mappings, node) {
		dma_unmap_resource(sat.ctrl->cntrl_dev, map->iova, map->size,
				   DMA_BIDIRECTIONAL, 0);
		list_del(&map->node);
		kfree(map);
	}
}

static int sat_rpmsg_probe(struct rpmsg_device *rpdev)
{
	struct device_node *edge = rpdev->dev.parent->of_node;
	const char *label = NULL;

	if (of_property_read_string(edge, "label", &label) ||
	    (strcmp(label, "lpass") && strcmp(label, "adsp"))) {
		dev_info(&rpdev->dev, "ignoring non-ADSP mhi_sat edge (%s)\n",
			 label ? label : "unknown");
		return 0;
	}

	guard(mutex)(&sat_lock);
	if (sat.rpdev)
		return -EBUSY;
	WRITE_ONCE(sat.rpdev, rpdev);
	queue_work(sat_wq, &connect_work);
	return 0;
}

static void sat_rpmsg_remove(struct rpmsg_device *rpdev)
{
	guard(mutex)(&sat_lock);
	if (rpdev != sat.rpdev)
		return;
	WRITE_ONCE(sat.rpdev, NULL);
	sat_disconnect(false);
}

static int sat_probe(struct mhi_device *dev, const struct mhi_device_id *id)
{
	struct mhi_controller *ctrl = dev->mhi_cntrl;
	struct pci_dev *pci;
	int i = id->driver_data;

	if (!dev_is_pci(ctrl->cntrl_dev) || !dev->dl_chan || dev->dl_chan_id != channel_ids[i] ||
	    !dev->dl_chan->offload_ch || ctrl->total_ev_rings <= SAT_ER)
		return -ENODEV;
	pci = to_pci_dev(ctrl->cntrl_dev);
	if (pci->device != 0x306 || pci_domain_nr(pci->bus) != 2 ||
	    pci->bus->number != 1 || PCI_SLOT(pci->devfn))
		return -ENODEV;
	guard(mutex)(&sat_lock);
	if ((sat.ctrl && sat.ctrl != ctrl) || sat.dev[i])
		return -EBUSY;
	WRITE_ONCE(sat.ctrl, ctrl);
	sat.dev[i] = dev;
	queue_work(sat_wq, &connect_work);
	return 0;
}

static void sat_remove(struct mhi_device *dev)
{
	int i;

	flush_work(&error_work);
	guard(mutex)(&sat_lock);
	sat_disconnect(true);
	for (i = 0; i < ARRAY_SIZE(sat.dev); i++)
		if (sat.dev[i] == dev)
			sat.dev[i] = NULL;
	if (!memchr_inv(sat.dev, 0, sizeof(sat.dev)))
		WRITE_ONCE(sat.ctrl, NULL);
}

static const struct mhi_device_id sat_ids[] = {
	{ .chan = "ADSP_0", .driver_data = 0 },
	{ .chan = "ADSP_1", .driver_data = 1 },
	{ .chan = "ADSP_2", .driver_data = 2 },
	{ .chan = "ADSP_3", .driver_data = 3 },
	{}
};
MODULE_DEVICE_TABLE(mhi, sat_ids);

static struct mhi_driver sat_driver = {
	.driver.name = "mhi_sat",
	.id_table = sat_ids,
	.probe = sat_probe,
	.remove = sat_remove,
	.status_cb = sat_status,
};

static const struct rpmsg_device_id sat_rpmsg_ids[] = {
	{ .name = "mhi_sat" },
	{}
};
MODULE_DEVICE_TABLE(rpmsg, sat_rpmsg_ids);

static struct rpmsg_driver sat_rpmsg = {
	.drv.name = "mhi_sat",
	.id_table = sat_rpmsg_ids,
	.probe = sat_rpmsg_probe,
	.remove = sat_rpmsg_remove,
	.callback = sat_rx,
};

static int __init sat_init(void)
{
	int ret;

	sat_wq = alloc_ordered_workqueue("mhi_sat", 0);
	if (!sat_wq)
		return -ENOMEM;
	ret = register_rpmsg_driver(&sat_rpmsg);
	if (ret)
		goto destroy;
	ret = atomic_notifier_chain_register(&mhi_sat_fatal_chain, &sat_fatal_nb);
	if (ret)
		goto unregister_rpmsg;
	ret = mhi_driver_register(&sat_driver);
	if (!ret)
		return 0;
	atomic_notifier_chain_unregister(&mhi_sat_fatal_chain, &sat_fatal_nb);
unregister_rpmsg:
	unregister_rpmsg_driver(&sat_rpmsg);
destroy:
	destroy_workqueue(sat_wq);
	return ret;
}
module_init(sat_init);

static void __exit sat_exit(void)
{
	atomic_notifier_chain_unregister(&mhi_sat_fatal_chain, &sat_fatal_nb);
	mhi_driver_unregister(&sat_driver);
	unregister_rpmsg_driver(&sat_rpmsg);
	destroy_workqueue(sat_wq);
}
module_exit(sat_exit);

MODULE_DESCRIPTION("SDX55M ADSP MHI satellite");
MODULE_LICENSE("GPL");
