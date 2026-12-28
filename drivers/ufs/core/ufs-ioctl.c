// SPDX-License-Identifier: GPL-2.0-only
/*
 * UFS query ioctl of the Qualcomm vendor kernels
 *
 * The daemon that gives the secure world access to the RPMB unit works with
 * /dev/sg* and asks for the device, geometry and unit descriptors through this
 * ioctl. Only reading is possible.
 *
 * Copyright (c) 2013-2020, The Linux Foundation. All rights reserved.
 */

#include <linux/slab.h>
#include <linux/uaccess.h>
#include <scsi/scsi_cmnd.h>
#include <scsi/scsi_common.h>
#include <scsi/scsi_device.h>
#include <uapi/scsi/ufs/ioctl.h>
#include "ufshcd-priv.h"

static int ufs_ioctl_read_desc(struct ufs_hba *hba, u8 lun,
			       struct ufs_ioctl_query_data *q,
			       struct ufs_ioctl_query_data __user *arg)
{
	int len = min_t(int, QUERY_DESC_MAX_SIZE, q->buf_size), ret;
	u8 index = 0, *desc;

	switch (q->idn) {
	case QUERY_DESC_IDN_DEVICE:
	case QUERY_DESC_IDN_CONFIGURATION:
	case QUERY_DESC_IDN_INTERCONNECT:
	case QUERY_DESC_IDN_GEOMETRY:
	case QUERY_DESC_IDN_POWER:
	case QUERY_DESC_IDN_HEALTH:
		break;
	case QUERY_DESC_IDN_STRING:
		if (len && get_user(index, arg->buffer))
			return -EFAULT;
		break;
	case QUERY_DESC_IDN_UNIT:
		if (!ufs_is_valid_unit_desc_lun(&hba->dev_info, lun))
			return -EINVAL;
		index = lun;
		break;
	default:
		return -EINVAL;
	}
	if (len < QUERY_DESC_HDR_SIZE)
		return -EINVAL;

	desc = kzalloc(len, GFP_KERNEL);
	if (!desc)
		return -ENOMEM;

	ret = ufshcd_query_descriptor_retry(hba, UPIU_QUERY_OPCODE_READ_DESC,
					    q->idn, index, 0, desc, &len);
	if (!ret) {
		q->buf_size = min_t(int, q->buf_size, len);
		if (copy_to_user(arg->buffer, desc, q->buf_size))
			ret = -EFAULT;
	}
	kfree(desc);
	return ret;
}

static int ufs_ioctl_read_attr(struct ufs_hba *hba, u8 lun,
			       struct ufs_ioctl_query_data *q,
			       struct ufs_ioctl_query_data __user *arg)
{
	u8 index = 0;
	u32 val;
	int ret;

	switch (q->idn) {
	case QUERY_ATTR_IDN_BOOT_LU_EN:
	case QUERY_ATTR_IDN_POWER_MODE:
	case QUERY_ATTR_IDN_ACTIVE_ICC_LVL:
	case QUERY_ATTR_IDN_OOO_DATA_EN:
	case QUERY_ATTR_IDN_BKOPS_STATUS:
	case QUERY_ATTR_IDN_PURGE_STATUS:
	case QUERY_ATTR_IDN_MAX_DATA_IN:
	case QUERY_ATTR_IDN_MAX_DATA_OUT:
	case QUERY_ATTR_IDN_REF_CLK_FREQ:
	case QUERY_ATTR_IDN_CONF_DESC_LOCK:
	case QUERY_ATTR_IDN_MAX_NUM_OF_RTT:
	case QUERY_ATTR_IDN_EE_CONTROL:
	case QUERY_ATTR_IDN_EE_STATUS:
	case QUERY_ATTR_IDN_SECONDS_PASSED:
		break;
	case QUERY_ATTR_IDN_DYN_CAP_NEEDED:
	case QUERY_ATTR_IDN_CORR_PRG_BLK_NUM:
		index = lun;
		break;
	default:
		return -EINVAL;
	}

	ret = ufshcd_query_attr(hba, UPIU_QUERY_OPCODE_READ_ATTR, q->idn, index,
				0, &val);
	if (ret)
		return ret;

	q->buf_size = sizeof(val);
	return copy_to_user(arg->buffer, &val, sizeof(val)) ? -EFAULT : 0;
}

static int ufs_ioctl_read_flag(struct ufs_hba *hba,
			       struct ufs_ioctl_query_data *q,
			       struct ufs_ioctl_query_data __user *arg)
{
	bool flag;
	int ret;

	switch (q->idn) {
	case QUERY_FLAG_IDN_FDEVICEINIT:
	case QUERY_FLAG_IDN_PERMANENT_WPE:
	case QUERY_FLAG_IDN_PWR_ON_WPE:
	case QUERY_FLAG_IDN_BKOPS_EN:
	case QUERY_FLAG_IDN_PURGE_ENABLE:
	case QUERY_FLAG_IDN_FPHYRESOURCEREMOVAL:
	case QUERY_FLAG_IDN_BUSY_RTC:
		break;
	default:
		return -EINVAL;
	}

	ret = ufshcd_query_flag(hba, UPIU_QUERY_OPCODE_READ_FLAG, q->idn, 0,
				&flag);
	if (ret)
		return ret;

	q->buf_size = 1;
	return put_user((u8)flag, arg->buffer) ? -EFAULT : 0;
}

int ufshcd_query_ioctl(struct scsi_device *sdev, unsigned int cmd,
		       void __user *buffer)
{
	struct ufs_ioctl_query_data __user *arg = buffer;
	struct ufs_hba *hba = shost_priv(sdev->host);
	u8 lun = ufshcd_scsi_to_upiu_lun(sdev->lun);
	struct ufs_ioctl_query_data q;
	struct scsi_sense_hdr sshdr;
	int ret;

	if (cmd != UFS_IOCTL_QUERY)
		return -ENOIOCTLCMD;
	if (copy_from_user(&q, arg, sizeof(q)))
		return -EFAULT;

	/*
	 * Nothing in the kernel uses the RPMB unit, so the unit attention of
	 * the last reset is still pending. The daemon does not expect that:
	 * take it away here, before its first real command.
	 */
	if (lun == UFS_UPIU_RPMB_WLUN)
		scsi_test_unit_ready(sdev, 10 * HZ, 3, &sshdr);

	down(&hba->host_sem);
	if (!ufshcd_is_user_access_allowed(hba)) {
		ret = -EBUSY;
		goto out;
	}

	ufshcd_rpm_get_sync(hba);
	switch (q.opcode) {
	case UPIU_QUERY_OPCODE_READ_DESC:
		ret = ufs_ioctl_read_desc(hba, lun, &q, arg);
		break;
	case UPIU_QUERY_OPCODE_READ_ATTR:
		ret = ufs_ioctl_read_attr(hba, lun, &q, arg);
		break;
	case UPIU_QUERY_OPCODE_READ_FLAG:
		ret = ufs_ioctl_read_flag(hba, &q, arg);
		break;
	default:
		ret = -EINVAL;
	}
	ufshcd_rpm_put_sync(hba);

	if (!ret && copy_to_user(arg, &q, sizeof(q)))
		ret = -EFAULT;
out:
	up(&hba->host_sem);
	return ret;
}
