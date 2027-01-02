#ifndef _CLK_MT6785_PG_H_
#define _CLK_MT6785_PG_H_
enum subsys_id {
	SYS_MD1 = 0,
	NR_SYSS,
};
struct pg_callbacks {
	void (*before_off)(enum subsys_id sys);
	void (*after_on)(enum subsys_id sys);
	void (*debug_dump)(enum subsys_id sys);
};
static inline void register_pg_callback(struct pg_callbacks *pgcb) {}
static inline void subsys_if_on(void) {}
#endif
