#pragma once
#include <stddef.h>
void sysinfo_init(void);
int sysinfo_line(char *out, size_t size);   // "SYS: ..." line, loads since the previous call
