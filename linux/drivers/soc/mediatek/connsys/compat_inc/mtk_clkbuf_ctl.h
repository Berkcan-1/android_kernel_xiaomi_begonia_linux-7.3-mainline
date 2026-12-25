#ifndef _MTK_CLKBUF_CTL_H_
#define _MTK_CLKBUF_CTL_H_
#include <linux/types.h>
enum clk_buf_id {
	CLK_BUF_BB_MD = 0,
	CLK_BUF_CONN = 1,
	CLK_BUF_NFC = 2,
	CLK_BUF_RF = 3,
	CLK_BUF_AUDIO = 4,
	CLK_BUF_CHG = 5,
	CLK_BUF_UFS = 6,
	CLK_BUF_INVALID = 7,
};
enum clk_buf_ret_type {
	CLK_BUF_DISABLE = 0,
	CLK_BUF_ENABLE = 1,
	CLK_BUF_NOT_SUPPORT = 2,
	CLK_BUF_OK = 3,
	CLK_BUF_FAIL = 4,
};
bool clk_buf_ctrl(enum clk_buf_id id, bool onoff);
bool is_clk_buf_from_pmic(void);
void clk_buf_dump_clkbuf_log(void);
#endif
