#include <linux/perf_event.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <cerrno>
#include <cstdio>
#include <cstring>
int main(){perf_event_attr a{};a.type=PERF_TYPE_HARDWARE;a.size=sizeof(a);a.config=PERF_COUNT_HW_CPU_CYCLES;a.disabled=1;a.exclude_kernel=1;a.exclude_hv=1;a.pinned=1;int fd=syscall(SYS_perf_event_open,&a,0,-1,-1,0);if(fd<0){printf("PERF_COUNT_HW_CPU_CYCLES unavailable: %s\n",strerror(errno));return 0;}close(fd);puts("PMU event available (no cycles collected in sweep)");}
