#ifndef SHIM_LOG_H
#define SHIM_LOG_H
#include <stdint.h>
typedef uint16_t logVarId_t;
logVarId_t logGetVarId(const char *group, const char *name);
float logGetFloat(logVarId_t id);
#define LOG_GROUP_START(NAME) static void shim_log_group_##NAME(void) {
#define LOG_ADD(TYPE, NAME, ADDRESS) (void)(ADDRESS);
#define LOG_GROUP_STOP(NAME) } static void (*shim_log_keep_##NAME)(void) __attribute__((unused)) = shim_log_group_##NAME;
#define PARAM_GROUP_START(NAME) static void shim_param_group_##NAME(void) {
#define PARAM_ADD(TYPE, NAME, ADDRESS) (void)(ADDRESS);
#define PARAM_ADD_CORE(TYPE, NAME, ADDRESS) (void)(ADDRESS);
#define PARAM_GROUP_STOP(NAME) } static void (*shim_param_keep_##NAME)(void) __attribute__((unused)) = shim_param_group_##NAME;
#endif
