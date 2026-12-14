#pragma once
#include <stdio.h>
extern int g_log_quiet;
#define ESP_LOGE(tag, fmt, ...) do { if (!g_log_quiet) printf("[E %-6s] " fmt "\n", tag, ##__VA_ARGS__); } while (0)
#define ESP_LOGW(tag, fmt, ...) do { if (!g_log_quiet) printf("[W %-6s] " fmt "\n", tag, ##__VA_ARGS__); } while (0)
#define ESP_LOGI(tag, fmt, ...) do { if (!g_log_quiet) printf("[I %-6s] " fmt "\n", tag, ##__VA_ARGS__); } while (0)
#define ESP_LOGD(tag, fmt, ...) do { } while (0)
