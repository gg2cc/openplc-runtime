#include "cJSON.h"
#include <assert.h>
#include <errno.h>
#include <linux/can.h>
#include <pthread.h>
#include <stdatomic.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

int test_thread_create(pthread_t *thread, const pthread_attr_t *attr, void *(*proc)(void *),
                       void *arg);
int test_thread_join(pthread_t thread, void **result);

#define can_socket_open test_socket_open
#define can_socket_close test_socket_close
#define can_socket_read test_socket_read
#define can_netlink_configure_and_up test_configure_and_up
#define can_netlink_is_up test_is_up
#define pthread_create test_thread_create
#define pthread_join test_thread_join
#include "../../core/src/drivers/plugins/native/can/can_plugin.c"
#undef can_socket_open
#undef can_socket_close
#undef can_socket_read
#undef can_netlink_configure_and_up
#undef can_netlink_is_up
#undef pthread_create
#undef pthread_join

int can_socket_read(int fd, uint32_t *can_id, bool *eff, bool *rtr, uint8_t *dlc, uint8_t *payload);

static pthread_mutex_t received_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t received_cond;
static unsigned read_started;
static int writes[2];
static int peers[2];
static int opened_fds[2];
static int failed_open = -1;
static int failed_create;
static int create_calls;
static int join_calls;
static int close_calls;
static atomic_int logged_errors;
static atomic_bool fail_read_on_iface0;
static IEC_BOOL tx_enabled;
static IEC_BOOL *bool_outputs[4][8];
static IEC_BYTE tx_values[2]     = {0x56, 0x78};
static IEC_BYTE *byte_outputs[4] = {&tx_values[0], &tx_values[1]};

static struct timespec deadline_after_ms(long ms)
{
    struct timespec deadline;
    assert(clock_gettime(CLOCK_MONOTONIC, &deadline) == 0);
    deadline.tv_nsec += ms * 1000000L;
    deadline.tv_sec += deadline.tv_nsec / 1000000000L;
    deadline.tv_nsec %= 1000000000L;
    return deadline;
}

static uint64_t monotonic_ms(void)
{
    struct timespec now;
    assert(clock_gettime(CLOCK_MONOTONIC, &now) == 0);
    return (uint64_t)now.tv_sec * 1000 + now.tv_nsec / 1000000;
}

static void log_ignore(const char *fmt, ...)
{
    (void)fmt;
}

static void log_error(const char *fmt, ...)
{
    (void)fmt;
    logged_errors++;
}

int test_configure_and_up(const can_hardware_config_t *hw, plugin_logger_t *logger)
{
    (void)hw;
    (void)logger;
    return 0;
}

bool test_is_up(const char *ifname)
{
    (void)ifname;
    return true;
}

int test_socket_open(const char *ifname, plugin_logger_t *logger)
{
    (void)logger;
    int idx = strcmp(ifname, "testcan0") == 0 ? 0 : 1;
    if (idx == failed_open)
        return -1;
    int pair[2];
    assert(socketpair(AF_UNIX, SOCK_DGRAM, 0, pair) == 0);
    struct timeval timeout = {.tv_sec = 0, .tv_usec = 500000};
    assert(setsockopt(pair[0], SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0);
    opened_fds[idx] = pair[0];
    peers[idx]      = pair[1];
    return pair[0];
}

void test_socket_close(int fd)
{
    assert(!g_rx_running);
    for (int i = 0; i < MAX_CAN_INTERFACES; i++)
        assert(!g_rx_workers[i].started);
    close_calls++;
    assert(close(fd) == 0);
}

int test_socket_read(int fd, uint32_t *can_id, bool *eff, bool *rtr, uint8_t *dlc, uint8_t *payload)
{
    int idx = fd == opened_fds[0] ? 0 : 1;
    assert(fd == opened_fds[idx]);
    assert(pthread_mutex_lock(&received_mutex) == 0);
    read_started |= 1U << idx;
    assert(pthread_cond_signal(&received_cond) == 0);
    assert(pthread_mutex_unlock(&received_mutex) == 0);
    if (idx == 0 && atomic_exchange(&fail_read_on_iface0, false))
    {
        errno = EIO;
        return -1;
    }
    return can_socket_read(fd, can_id, eff, rtr, dlc, payload);
}

int test_thread_create(pthread_t *thread, const pthread_attr_t *attr, void *(*proc)(void *),
                       void *arg)
{
    if (++create_calls == failed_create)
        return EAGAIN;
    return pthread_create(thread, attr, proc, arg);
}

int test_thread_join(pthread_t thread, void **result)
{
    assert(!g_rx_running);
    join_calls++;
    return pthread_join(thread, result);
}

static int journal_int(int type, int index, int value)
{
    assert(type == 5 && index >= 0 && index < 2);
    assert(pthread_mutex_lock(&received_mutex) == 0);
    assert(value == (index == 0 ? 0x1200 : 0x3400) + writes[index]);
    writes[index]++;
    assert(pthread_cond_signal(&received_cond) == 0);
    assert(pthread_mutex_unlock(&received_mutex) == 0);
    return 0;
}

static void wait_reads(unsigned mask)
{
    struct timespec deadline = deadline_after_ms(250);
    assert(pthread_mutex_lock(&received_mutex) == 0);
    while ((read_started & mask) != mask)
        assert(pthread_cond_timedwait(&received_cond, &received_mutex, &deadline) == 0);
    assert(pthread_mutex_unlock(&received_mutex) == 0);
}

static void wait_writes(int count0, int count1)
{
    struct timespec deadline = deadline_after_ms(250);
    assert(pthread_mutex_lock(&received_mutex) == 0);
    while (writes[0] < count0 || writes[1] < count1)
        assert(pthread_cond_timedwait(&received_cond, &received_mutex, &deadline) == 0);
    assert(writes[0] == count0 && writes[1] == count1);
    assert(pthread_mutex_unlock(&received_mutex) == 0);
}

static void send_frame(int idx, int sequence)
{
    uint16_t value               = (idx == 0 ? 0x1200 : 0x3400) + sequence;
    struct can_frame frame       = {.can_id = 0x123, .can_dlc = 2};
    frame.data[idx == 0 ? 0 : 1] = value & 0xff;
    frame.data[idx == 0 ? 1 : 0] = value >> 8;
    assert(send(peers[idx], &frame, sizeof(frame), 0) == sizeof(frame));
}

static void prepare(void)
{
    read_started = 0;
    memset(writes, 0, sizeof(writes));
    create_calls = join_calls = close_calls = 0;
    for (int i = 0; i < 2; i++)
        peers[i] = opened_fds[i] = -1;
}

static void finish(int expected_threads, int expected_sockets)
{
    uint64_t before = monotonic_ms();
    stop_loop();
    assert(monotonic_ms() - before < 900);
    assert(join_calls == expected_threads && close_calls == expected_sockets);
    stop_loop();
    assert(join_calls == expected_threads && close_calls == expected_sockets);
    for (int i = 0; i < 2; i++)
    {
        assert(g_can_fds[i] == -1);
        if (peers[i] >= 0)
            assert(close(peers[i]) == 0);
    }
}

static void test_independent_reception(void)
{
    uint64_t previous_rx_count = g_rx_count;
    prepare();
    assert(start_loop() == 0);
    wait_reads(3);
    int previous_errors = logged_errors;
    assert(start_loop() == -1);
    assert(logged_errors > previous_errors);

    uint64_t before = monotonic_ms();
    send_frame(1, 0);
    wait_writes(0, 1);
    assert(monotonic_ms() - before < 250);
    assert(g_rx_count_by_iface[0] == 0 && g_rx_count_by_iface[1] == 1);
    assert(!interface_data_ok(&g_config.interfaces[0], 0, get_time_ms()));
    assert(interface_data_ok(&g_config.interfaces[1], 1, get_time_ms()));

    send_frame(0, 0);
    wait_writes(1, 1);
    for (int i = 1; i < 64; i++)
    {
        send_frame(0, i);
        send_frame(1, i);
    }
    wait_writes(64, 64);
    assert(g_rx_count == previous_rx_count + 128);
    assert(g_rx_count_by_iface[0] == 64 && g_rx_count_by_iface[1] == 64);
    assert(g_rx_errors_by_iface[0] == 0 && g_rx_errors_by_iface[1] == 0);

    char stats[4096];
    assert(get_stats(stats, sizeof(stats)) == 0);
    cJSON *root = cJSON_Parse(stats);
    assert(root);
    cJSON *interfaces = cJSON_GetObjectItem(root, "interfaces");
    for (int i = 0; i < 2; i++)
    {
        cJSON *iface  = cJSON_GetObjectItem(interfaces, i == 0 ? "testcan0" : "testcan1");
        cJSON *fields = cJSON_GetObjectItem(iface, "fields");
        assert(cJSON_GetObjectItem(cJSON_GetArrayItem(fields, 1), "value")->valueint == 64);
        assert(cJSON_IsTrue(cJSON_GetObjectItem(cJSON_GetArrayItem(fields, 6), "value")));
        uint64_t last_rx = g_last_rx_ms[i];
        assert(interface_data_ok(&g_config.interfaces[i], i, last_rx - 1));
        assert(!interface_data_ok(&g_config.interfaces[i], i, last_rx + 3001));
    }
    cJSON_Delete(root);

    for (int enabled = 0; enabled <= 1; enabled++)
    {
        tx_enabled = enabled;
        cycle_end();
        for (int i = 0; i < 2; i++)
        {
            struct can_frame frame;
            ssize_t received = recv(peers[i], &frame, sizeof(frame), MSG_DONTWAIT);
            if (enabled)
            {
                assert(received == sizeof(frame));
                assert(frame.can_id == 0x456 && frame.can_dlc == 1);
                assert(frame.data[0] == tx_values[i]);
                assert(g_tx_count_by_iface[i] == 1);
            }
            else
            {
                assert(received == -1 && (errno == EAGAIN || errno == EWOULDBLOCK));
                assert(g_tx_count_by_iface[i] == 0);
            }
        }
    }
    finish(2, 2);

    prepare();
    assert(start_loop() == 0);
    wait_reads(3);
    send_frame(0, 0);
    wait_writes(1, 0);
    assert(g_rx_count_by_iface[0] == 1 && g_rx_count_by_iface[1] == 0);
    finish(2, 2);
}

static void test_partial_start_failure(void)
{
    for (int fail_at = 1; fail_at <= 2; fail_at++)
    {
        prepare();
        failed_create       = fail_at;
        int previous_errors = logged_errors;
        assert(start_loop() == -1);
        assert(logged_errors > previous_errors);
        assert(!g_rx_running && g_can_fd_count == 0);
        finish(fail_at - 1, 2);
    }
    failed_create = 0;
}

static void test_degraded_reception(void)
{
    prepare();
    failed_open = 0;
    assert(start_loop() == 0);
    wait_reads(2);
    send_frame(1, 0);
    wait_writes(0, 1);
    assert(g_rx_count_by_iface[0] == 0 && g_rx_count_by_iface[1] == 1);
    finish(1, 1);
    failed_open = -1;
}

static void test_read_error_isolation(void)
{
    prepare();
    fail_read_on_iface0 = true;
    assert(start_loop() == 0);
    wait_reads(3);
    send_frame(1, 0);
    wait_writes(0, 1);
    send_frame(0, 0);
    wait_writes(1, 1);
    assert(g_rx_errors_by_iface[0] == 1 && g_rx_errors_by_iface[1] == 0);
    finish(2, 2);
}

int main(void)
{
    pthread_condattr_t attr;
    assert(pthread_condattr_init(&attr) == 0);
    assert(pthread_condattr_setclock(&attr, CLOCK_MONOTONIC) == 0);
    assert(pthread_cond_init(&received_cond, &attr) == 0);
    assert(pthread_condattr_destroy(&attr) == 0);

    char path[] = "/tmp/openplc-can-rx-XXXXXX";
    int fd      = mkstemp(path);
    assert(fd >= 0);
    FILE *config = fdopen(fd, "w");
    assert(config);
    assert(fputs("{\"interfaces\":[", config) >= 0);
    for (int i = 0; i < 2; i++)
        assert(fprintf(config,
                       "%s{\"interface\":\"testcan%d\",\"rx_frames\":[{"
                       "\"can_id\":\"0x123\",\"dlc\":2,\"byte_order\":\"%s\","
                       "\"mappings\":[{\"byte_offset\":0,\"data_type\":\"u16\","
                       "\"plc_address\":\"%%IW%d\"}]}],"
                       "\"tx_frames\":[{\"can_id\":\"0x456\",\"dlc\":1,"
                       "\"trigger\":\"on_change\",\"enable_plc_address\":\"%%QX0.0\","
                       "\"mappings\":[{\"byte_offset\":0,\"data_type\":\"u8\","
                       "\"plc_address\":\"%%QB%d\"}]}]}",
                       i ? "," : "", i, i == 0 ? "little" : "big", i, i) > 0);
    assert(fputs("]}", config) >= 0);
    assert(fclose(config) == 0);
    plugin_runtime_args_t args = {0};
    args.buffer_size           = 4;
    args.log_info = args.log_warn = args.log_debug = log_ignore;
    args.log_error                                 = log_error;
    args.journal_write_int                         = journal_int;
    bool_outputs[0][0]                             = &tx_enabled;
    args.bool_output                               = bool_outputs;
    args.byte_output                               = byte_outputs;
    assert(snprintf(args.plugin_specific_config_file_path,
                    sizeof(args.plugin_specific_config_file_path), "%s", path) > 0);
    assert(init(&args) == 0);

    test_independent_reception();
    test_partial_start_failure();
    test_degraded_reception();
    test_read_error_isolation();
    cleanup();
    assert(unlink(path) == 0);
    assert(pthread_cond_destroy(&received_cond) == 0);
    assert(pthread_mutex_destroy(&received_mutex) == 0);
    puts("CAN RX isolation, mapping, stats and lifecycle tests passed");
    return 0;
}
