#define _GNU_SOURCE
#include <assert.h>
#include <errno.h>
#include <stdatomic.h>
#include <sys/ioctl.h>
#include <sys/socket.h>

static atomic_uint driver_ioctl_calls;

static inline int test_ioctl(int fd, unsigned long request, ...)
{
    (void)fd;
    (void)request;
    atomic_fetch_add(&driver_ioctl_calls, 1);
    errno = EACCES;
    return -1;
}

#define ioctl test_ioctl
#include "../../core/src/drivers/plugins/native/serial/serial_plugin.c"
#undef ioctl

static pthread_mutex_t image_mutex = PTHREAD_MUTEX_INITIALIZER;
static IEC_BYTE input_bytes[1024], output_bytes[1024];
static IEC_UINT input_words[1024], output_words[1024];
static IEC_BOOL output_bits[1024][8];
static IEC_BYTE *input_byte_ptrs[1024], *output_byte_ptrs[1024];
static IEC_UINT *input_word_ptrs[1024], *output_word_ptrs[1024];
static IEC_BOOL *output_bit_ptrs[1024][8];
static char config_path[256], device_path[256];
static atomic_bool reject_journal;
static atomic_uint error_logs, warn_logs;

static void lock_image(void)
{
    assert(pthread_mutex_lock(&image_mutex) == 0);
}
static void unlock_image(void)
{
    assert(pthread_mutex_unlock(&image_mutex) == 0);
}
static void log_message(const char *format, ...)
{
    (void)format;
}

static void log_error_message(const char *format, ...)
{
    (void)format;
    atomic_fetch_add(&error_logs, 1);
}

static void log_warn_message(const char *format, ...)
{
    (void)format;
    atomic_fetch_add(&warn_logs, 1);
}

static int write_byte(int type, int index, int value)
{
    assert(type == 3 && index >= 0 && index < 1024);
    if (atomic_load(&reject_journal))
        return -1;
    lock_image();
    input_bytes[index] = (IEC_BYTE)value;
    unlock_image();
    return 0;
}

static int write_word(int type, int index, int value)
{
    assert(type == 5 && index >= 0 && index < 1024);
    if (atomic_load(&reject_journal))
        return -1;
    lock_image();
    input_words[index] = (IEC_UINT)value;
    unlock_image();
    return 0;
}

static int word(int index)
{
    lock_image();
    int value = input_words[index];
    unlock_image();
    return value;
}

static int status(void)
{
    lock_image();
    int value = input_bytes[64];
    unlock_image();
    return value;
}

static void wait_word(int index, int value)
{
    uint64_t deadline = now_ms() + 2500;
    while (word(index) != value && now_ms() < deadline)
        usleep(1000);
    assert(word(index) == value);
}

static void wait_connected(bool value)
{
    uint64_t deadline = now_ms() + 2500;
    while (atomic_load(&ports[0].connected) != value && now_ms() < deadline)
        usleep(1000);
    assert(atomic_load(&ports[0].connected) == value);
}

static int create_pty(void)
{
    int master = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    assert(master >= 0);
    assert(grantpt(master) == 0 && unlockpt(master) == 0);
    const char *slave = ptsname(master);
    assert(slave && symlink(slave, device_path) == 0);
    return master;
}

static cJSON *make_config(void)
{
    cJSON *root  = cJSON_CreateObject();
    cJSON *array = cJSON_AddArrayToObject(root, "ports");
    cJSON *port  = cJSON_CreateObject();
    assert(root && array && port && cJSON_AddItemToArray(array, port));
    assert(cJSON_AddStringToObject(port, "serial_port", device_path));
    assert(cJSON_AddNumberToObject(port, "baud_rate", 9600));
    assert(cJSON_AddNumberToObject(port, "data_bits", 8));
    assert(cJSON_AddNumberToObject(port, "stop_bits", 1));
    assert(cJSON_AddStringToObject(port, "parity", "N"));
    assert(cJSON_AddStringToObject(port, "rx_address", "%IB0"));
    assert(cJSON_AddNumberToObject(port, "rx_capacity", 64));
    assert(cJSON_AddStringToObject(port, "rx_length_address", "%IW0"));
    assert(cJSON_AddStringToObject(port, "rx_sequence_address", "%IW1"));
    assert(cJSON_AddStringToObject(port, "tx_address", "%QB0"));
    assert(cJSON_AddNumberToObject(port, "tx_capacity", 64));
    assert(cJSON_AddStringToObject(port, "tx_length_address", "%QW0"));
    assert(cJSON_AddStringToObject(port, "tx_trigger_address", "%QX0.0"));
    assert(cJSON_AddStringToObject(port, "tx_sequence_address", "%IW2"));
    assert(cJSON_AddStringToObject(port, "status_address", "%IB64"));
    assert(cJSON_AddNumberToObject(port, "idle_gap_ms", 20));
    assert(cJSON_AddNumberToObject(port, "tx_timeout_ms", 1000));
    return root;
}

static void save_config(cJSON *root)
{
    char *json = cJSON_PrintUnformatted(root);
    assert(json);
    FILE *file = fopen(config_path, "wb");
    assert(file);
    size_t size = strlen(json);
    assert(fwrite(json, 1, size, file) == size);
    assert(fclose(file) == 0);
    cJSON_free(json);
}

static void check_rx(const unsigned char *data, int length, int sequence)
{
    wait_word(1, sequence);
    lock_image();
    assert(input_words[0] == length && memcmp(input_bytes, data, (size_t)length) == 0);
    unlock_image();
}

static void set_tx(const unsigned char *data, int length, bool trigger)
{
    lock_image();
    if (data)
        memcpy(output_bytes, data, (size_t)length);
    output_words[0]   = (IEC_UINT)length;
    output_bits[0][0] = trigger;
    unlock_image();
}

static void check_tx(int master, const unsigned char *data, int length)
{
    unsigned char received[MAX_BYTES];
    int total         = 0;
    uint64_t deadline = now_ms() + 2500;
    while (total < length && now_ms() < deadline)
    {
        ssize_t count = read(master, received + total, (size_t)(length - total));
        if (count > 0)
            total += (int)count;
        else
        {
            assert(count < 0 && (errno == EAGAIN || errno == EINTR));
            usleep(1000);
        }
    }
    assert(total == length && memcmp(received, data, (size_t)length) == 0);
}

int main(void)
{
    char directory[] = "/tmp/openplc-serial-test-XXXXXX";
    assert(mkdtemp(directory));
    assert(snprintf(config_path, sizeof(config_path), "%s/serial.json", directory) > 0);
    assert(snprintf(device_path, sizeof(device_path), "%s/port", directory) > 0);
    int master = create_pty();
    for (int i = 0; i < 1024; i++)
    {
        input_byte_ptrs[i]  = &input_bytes[i];
        output_byte_ptrs[i] = &output_bytes[i];
        input_word_ptrs[i]  = &input_words[i];
        output_word_ptrs[i] = &output_words[i];
        for (int j = 0; j < 8; j++)
            output_bit_ptrs[i][j] = &output_bits[i][j];
    }
    plugin_runtime_args_t runtime = {0};
    runtime.buffer_size           = 1024;
    runtime.byte_input            = input_byte_ptrs;
    runtime.byte_output           = output_byte_ptrs;
    runtime.int_input             = input_word_ptrs;
    runtime.int_output            = output_word_ptrs;
    runtime.bool_output           = output_bit_ptrs;
    runtime.image_lock            = lock_image;
    runtime.image_unlock          = unlock_image;
    runtime.journal_write_byte    = write_byte;
    runtime.journal_write_int     = write_word;
    runtime.log_info              = log_message;
    runtime.log_error             = log_error_message;
    runtime.log_warn              = log_warn_message;
    assert(snprintf(runtime.plugin_specific_config_file_path,
                    sizeof(runtime.plugin_specific_config_file_path), "%s", config_path) > 0);

    assert(init(&runtime) == 0 && port_count == 0 && error_logs == 0);
    assert(start_loop() == 0);
    cleanup();
    runtime.plugin_specific_config_file_path[0] = '\0';
    assert(init(&runtime) == 0 && port_count == 0 && error_logs == 0);
    assert(start_loop() == 0);
    cleanup();
    assert(snprintf(runtime.plugin_specific_config_file_path,
                    sizeof(runtime.plugin_specific_config_file_path), "%s", config_path) > 0);

    cJSON *root = make_config();
    cJSON *port = cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(root, "ports"), 0);
    assert(
        cJSON_ReplaceItemInObjectCaseSensitive(port, "rx_address", cJSON_CreateString("%IB1000")));
    save_config(root);
    assert(init(&runtime) == -1);
    assert(cJSON_ReplaceItemInObjectCaseSensitive(port, "rx_address", cJSON_CreateString("%IB0")));
    assert(
        cJSON_ReplaceItemInObjectCaseSensitive(port, "status_address", cJSON_CreateString("%IB1")));
    save_config(root);
    assert(init(&runtime) == -1);
    assert(cJSON_ReplaceItemInObjectCaseSensitive(port, "status_address",
                                                  cJSON_CreateString("%IB64")));
    assert(cJSON_ReplaceItemInObjectCaseSensitive(port, "tx_trigger_address",
                                                  cJSON_CreateString("%QX0.8")));
    save_config(root);
    assert(init(&runtime) == -1);
    assert(cJSON_ReplaceItemInObjectCaseSensitive(port, "tx_trigger_address",
                                                  cJSON_CreateString("%QX0.0")));
    cJSON *array = cJSON_GetObjectItemCaseSensitive(root, "ports");
    assert(cJSON_AddItemToArray(array, cJSON_Duplicate(port, true)));
    save_config(root);
    assert(init(&runtime) == -1);
    cJSON_DeleteItemFromArray(array, 1);
    save_config(root);
    assert(init(&runtime) == 0);

    cJSON_DeleteItemFromObject(port, "rx_address");
    save_config(root);
    assert(init(&runtime) == -1);
    assert(cJSON_AddStringToObject(port, "rx_address", "%IB0"));
    cJSON_DeleteItemFromObject(port, "rx_address");
    cJSON_DeleteItemFromObject(port, "rx_capacity");
    cJSON_DeleteItemFromObject(port, "rx_length_address");
    cJSON_DeleteItemFromObject(port, "rx_sequence_address");
    cJSON_DeleteItemFromObject(port, "idle_gap_ms");
    assert(cJSON_AddBoolToObject(port, "dmx512_enabled", true));
    save_config(root);
    unsigned warnings_before = atomic_load(&warn_logs);
    assert(init(&runtime) == 0 && ports[0].rx_enabled == false);
    assert(atomic_load(&warn_logs) == warnings_before + 1);
    input_byte_ptrs[0] = NULL;
    input_word_ptrs[0] = NULL;
    input_word_ptrs[1] = NULL;
    assert(start_loop() == 0);
    wait_connected(true);
    cleanup();
    input_byte_ptrs[0] = &input_bytes[0];
    input_word_ptrs[0] = &input_words[0];
    input_word_ptrs[1] = &input_words[1];
    assert(cJSON_AddStringToObject(port, "rx_address", "%IB0"));
    assert(cJSON_AddNumberToObject(port, "rx_capacity", 64));
    assert(cJSON_AddStringToObject(port, "rx_length_address", "%IW0"));
    assert(cJSON_AddStringToObject(port, "rx_sequence_address", "%IW1"));
    assert(cJSON_AddNumberToObject(port, "idle_gap_ms", 20));
    save_config(root);
    assert(init(&runtime) == 0 && ports[0].rx_enabled == true);

    assert(snprintf(runtime.plugin_specific_config_file_path,
                    sizeof(runtime.plugin_specific_config_file_path), "%s/child.json",
                    config_path) > 0);
    assert(init(&runtime) == -1);
    assert(snprintf(runtime.plugin_specific_config_file_path,
                    sizeof(runtime.plugin_specific_config_file_path), "%s", config_path) > 0);
    assert(init(&runtime) == 0);

    output_byte_ptrs[63] = NULL;
    assert(start_loop() == -1);
    output_byte_ptrs[63] = &output_bytes[63];
    assert(start_loop() == 0 && start_loop() == 0);
    wait_connected(true);

    const unsigned char binary[] = {0, 0xff, 0x11, 0x13, '\r', '\n', 'A'};
    assert(write(master, binary, 3) == 3);
    usleep(5000);
    assert(write(master, binary + 3, sizeof(binary) - 3) == (ssize_t)sizeof(binary) - 3);
    check_rx(binary, sizeof(binary), 1);
    unsigned char full[64];
    memset(full, 0x5a, sizeof(full));
    assert(write(master, full, sizeof(full)) == sizeof(full));
    check_rx(full, sizeof(full), 2);
    atomic_store(&ports[0].rx_frames, 65535);
    assert(write(master, binary, sizeof(binary)) == sizeof(binary));
    check_rx(binary, sizeof(binary), 0);

    set_tx(binary, sizeof(binary), true);
    check_tx(master, binary, sizeof(binary));
    wait_word(2, 1);
    usleep(40000);
    unsigned char byte;
    assert(read(master, &byte, 1) == -1 && errno == EAGAIN);
    set_tx(NULL, 0, false);
    usleep(20000);
    set_tx(NULL, 65, true);
    uint64_t deadline = now_ms() + 500;
    while (status() != 2 && now_ms() < deadline)
        usleep(1000);
    assert(status() == 2 && word(2) == 1);

    atomic_store(&reject_journal, true);
    unsigned before = atomic_load(&ports[0].rx_frames);
    assert(write(master, full, sizeof(full)) == sizeof(full));
    usleep(40000);
    assert(atomic_load(&ports[0].rx_frames) == before);
    atomic_store(&reject_journal, false);

    char stats[4096];
    assert(get_stats(stats, sizeof(stats)) == 0);
    cJSON *statistics = cJSON_Parse(stats);
    assert(statistics && cJSON_GetObjectItemCaseSensitive(statistics, "fields"));
    cJSON_Delete(statistics);
    assert(get_stats(stats, 8) == -1);

    assert(close(master) == 0);
    wait_connected(false);
    assert(unlink(device_path) == 0);
    master = create_pty();
    wait_connected(true);
    assert(write(master, binary, sizeof(binary)) == sizeof(binary));
    check_rx(binary, sizeof(binary), 1);
    uint64_t stopped_at = now_ms();
    stop_loop();
    assert(now_ms() - stopped_at < 250);
    stop_loop();
    set_tx(NULL, 0, false);
    assert(start_loop() == 0);
    wait_connected(true);
    assert(word(1) == 0 && word(2) == 0);
    set_tx(binary, sizeof(binary), true);
    check_tx(master, binary, sizeof(binary));
    wait_word(2, 1);
    cleanup();
    assert(atomic_load(&driver_ioctl_calls) == 0);

    assert(cJSON_AddStringToObject(port, "mode", "rs232"));
    save_config(root);
    assert(init(&runtime) == 0);
    cleanup();
    assert(cJSON_ReplaceItemInObjectCaseSensitive(port, "mode", cJSON_CreateString("rs485")));
    assert(cJSON_ReplaceItemInObjectCaseSensitive(port, "baud_rate", cJSON_CreateNumber(115200)));
    save_config(root);
    assert(init(&runtime) == 0);
    set_tx(NULL, 0, false);
    assert(start_loop() == 0);
    wait_connected(true);
    struct termios settings;
    assert(tcgetattr(master, &settings) == 0);
    assert(cfgetispeed(&settings) == B115200 && cfgetospeed(&settings) == B115200);
    assert((settings.c_cflag & CSIZE) == CS8);
    assert(!(settings.c_cflag & (PARENB | CSTOPB)));
    assert(write(master, binary, sizeof(binary)) == sizeof(binary));
    check_rx(binary, sizeof(binary), 1);
    set_tx(binary, sizeof(binary), true);
    check_tx(master, binary, sizeof(binary));
    wait_word(2, 1);
    cleanup();
    assert(atomic_load(&driver_ioctl_calls) == 0);

    int sockets[2];
    assert(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, sockets) == 0);
    unsigned char blocked[4096] = {0};
    while (write(sockets[0], blocked, sizeof(blocked)) > 0)
    {
    }
    assert(errno == EAGAIN);
    ports[0].tx_timeout_ms = 20;
    atomic_store(&running, true);
    uint64_t timeout_started = now_ms();
    assert(!send_bytes(&ports[0], sockets[0], binary, sizeof(binary)));
    assert(errno == ETIMEDOUT && now_ms() - timeout_started < 250);
    atomic_store(&running, false);
    assert(close(sockets[0]) == 0 && close(sockets[1]) == 0);

    port_count = MAX_PORTS;
    for (int i = 0; i < MAX_PORTS; i++)
    {
        atomic_store(&ports[i].rx_frames, UINT_MAX);
        atomic_store(&ports[i].tx_frames, UINT_MAX);
        atomic_store(&ports[i].errors, UINT_MAX);
    }
    assert(get_stats(stats, 1024) == 0);
    statistics = cJSON_Parse(stats);
    assert(statistics &&
           cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(statistics, "fields")) == MAX_PORTS);
    cJSON_Delete(statistics);
    assert(close(master) == 0);
    assert(unlink(device_path) == 0);
    assert(unlink(config_path) == 0);
    unsigned errors_before = error_logs;
    assert(init(&runtime) == 0 && port_count == 0 && error_logs == errors_before);
    assert(start_loop() == 0);
    for (int i = 0; i < MAX_PORTS; i++)
        assert(!ports[i].started);
    assert(get_stats(stats, sizeof(stats)) == 0);
    statistics = cJSON_Parse(stats);
    assert(statistics &&
           cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(statistics, "fields")) == 0);
    cJSON_Delete(statistics);
    cleanup();
    assert(rmdir(directory) == 0);
    cJSON_Delete(root);
    puts("serial: missing config skip, config validation, binary RX/TX, framing, edge trigger, "
         "journal failure, "
         "reconnect, restart and legacy mode compatibility without driver ioctls passed");
    return 0;
}
