/* SPDX-License-Identifier: GPL-2.0-only */
/* All UFS hosts in the dedicated lab config, including the emulated one.
 * Only media reads and discovery. No cache sync, UNMAP or MODE SELECT.
 */
static bool lab_scsi_allowed(const struct scsi_cmnd *cmd)
{
	if (cmd->sc_data_direction != DMA_FROM_DEVICE &&
	    cmd->sc_data_direction != DMA_NONE)
		return false;
	switch (cmd->cmnd[0]) {
	case TEST_UNIT_READY:
	case REQUEST_SENSE:
	case INQUIRY:
	case MODE_SENSE:
	case MODE_SENSE_10:
	case REPORT_LUNS:
	case READ_CAPACITY:
	case READ_6:
	case READ_10:
	case READ_12:
	case READ_16:
		return true;
	case SERVICE_ACTION_IN_16:
		return (cmd->cmnd[1] & 0x1f) == SAI_READ_CAPACITY_16;
	case MAINTENANCE_IN:
		return (cmd->cmnd[1] & 0x1f) == MI_REPORT_SUPPORTED_OPERATION_CODES;
	default:
		return false;
	}
}

static bool lab_mgmt_allowed(struct ufs_hba *hba, enum dev_cmd_type type)
{
	const struct utp_upiu_query *q = &hba->dev_cmd.query.request.upiu_req;

	if (type == DEV_CMD_TYPE_NOP)
		return true;
	if (type != DEV_CMD_TYPE_QUERY)
		return false;
	return q->opcode == UPIU_QUERY_OPCODE_READ_DESC ||
	       q->opcode == UPIU_QUERY_OPCODE_READ_ATTR ||
	       q->opcode == UPIU_QUERY_OPCODE_READ_FLAG ||
	       (q->opcode == UPIU_QUERY_OPCODE_SET_FLAG &&
		q->idn == QUERY_FLAG_IDN_FDEVICEINIT);
}
