#ifndef _CPU_CTRL_H_
#define _CPU_CTRL_H_
struct ppm_limit_data { int min; int max; };
static inline int update_userlimit_cpu_freq(int kicker, int num_cluster, struct ppm_limit_data *freq_limit) { return 0; }
static inline int update_userlimit_cpu_core(int kicker, int num_cluster, struct ppm_limit_data *core_limit) { return 0; }
#define CPU_KIR_WIFI 0
#endif
