#include "cJSON.h"
#include "plugin_logger.h"
#include "plugin_types.h"
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define MAX_PORTS 8
#define MAX_BYTES 1024

typedef struct
{
    char device[256];
    speed_t speed;
    int data_bits, stop_bits;
    char parity;
    bool rx_enabled;
    int rx_start, rx_capacity, rx_length, rx_sequence;
    int tx_start, tx_capacity, tx_length, tx_trigger, tx_bit, tx_sequence;
    int status, idle_gap_ms, tx_timeout_ms;
    pthread_t thread;
    bool started;
    atomic_bool connected;
    atomic_uint rx_frames, tx_frames, errors;
} serial_port_t;

static plugin_runtime_args_t args;
static plugin_logger_t logger;
static serial_port_t ports[MAX_PORTS];
static int port_count;
static atomic_bool running;

static uint64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000 + (uint64_t)ts.tv_nsec / 1000000;
}

static bool number(const cJSON *obj, const char *key, int min, int max, int *out)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (!cJSON_IsNumber(item) || !isfinite(item->valuedouble) || item->valuedouble < min ||
        item->valuedouble > max || item->valuedouble != (double)item->valueint)
        return false;
    *out = item->valueint;
    return true;
}

static const char *text(const cJSON *obj, const char *key)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(obj, key);
    return cJSON_IsString(item) ? item->valuestring : NULL;
}

static bool address(const cJSON *obj, const char *key, const char *prefix, int *index)
{
    const char *value = text(obj, key);
    if (!value || strncmp(value, prefix, 3) != 0 || value[3] < '0' || value[3] > '9')
        return false;
    char *end;
    errno  = 0;
    long n = strtol(value + 3, &end, 10);
    if (errno || *end || n < 0 || n >= args.buffer_size)
        return false;
    *index = (int)n;
    return true;
}

static bool trigger_address(const cJSON *obj, serial_port_t *port)
{
    const char *value = text(obj, "tx_trigger_address");
    if (!value || strncmp(value, "%QX", 3) != 0 || value[3] < '0' || value[3] > '9')
        return false;
    char *end;
    errno  = 0;
    long n = strtol(value + 3, &end, 10);
    if (errno || n < 0 || n >= args.buffer_size || *end != '.' || end[1] < '0' || end[1] > '7' ||
        end[2] != '\0')
        return false;
    port->tx_trigger = (int)n;
    port->tx_bit     = end[1] - '0';
    return true;
}

static speed_t baud_speed(int baud)
{
    switch (baud)
    {
    case 1200:
        return B1200;
    case 2400:
        return B2400;
    case 4800:
        return B4800;
    case 9600:
        return B9600;
    case 19200:
        return B19200;
    case 38400:
        return B38400;
    case 57600:
        return B57600;
    case 115200:
        return B115200;
#ifdef B230400
    case 230400:
        return B230400;
#endif
    default:
        return 0;
    }
}

static bool parse_port(const cJSON *obj, serial_port_t *port)
{
    const char *device = text(obj, "serial_port");
    const char *parity = text(obj, "parity");
    int baud;
    const cJSON *rx_address_item = cJSON_GetObjectItemCaseSensitive(obj, "rx_address");
    const cJSON *rx_capacity_item = cJSON_GetObjectItemCaseSensitive(obj, "rx_capacity");
    const cJSON *rx_length_item = cJSON_GetObjectItemCaseSensitive(obj, "rx_length_address");
    const cJSON *rx_sequence_item = cJSON_GetObjectItemCaseSensitive(obj, "rx_sequence_address");
    const cJSON *idle_gap_item = cJSON_GetObjectItemCaseSensitive(obj, "idle_gap_ms");
    int rx_field_count = (rx_address_item != NULL) + (rx_capacity_item != NULL) +
                         (rx_length_item != NULL) + (rx_sequence_item != NULL) +
                         (idle_gap_item != NULL);
    if (rx_field_count != 0 && rx_field_count != 5)
        return false;
    port->rx_enabled = rx_field_count == 5;
    if (!device || !device[0] || strlen(device) >= sizeof(port->device) || !parity ||
        strlen(parity) != 1 || !strchr("NEO", parity[0]) ||
        !number(obj, "baud_rate", 1200, 230400, &baud) || !(port->speed = baud_speed(baud)) ||
        !number(obj, "data_bits", 7, 8, &port->data_bits) ||
        !number(obj, "stop_bits", 1, 2, &port->stop_bits) ||
        !number(obj, "tx_capacity", 1, MAX_BYTES, &port->tx_capacity) ||
        !number(obj, "tx_timeout_ms", 10, 60000, &port->tx_timeout_ms) ||
        !address(obj, "tx_address", "%QB", &port->tx_start) ||
        !address(obj, "tx_length_address", "%QW", &port->tx_length) ||
        !trigger_address(obj, port) ||
        !address(obj, "tx_sequence_address", "%IW", &port->tx_sequence) ||
        !address(obj, "status_address", "%IB", &port->status) ||
        port->tx_capacity > args.buffer_size - port->tx_start ||
        (port->rx_enabled &&
         (!number(obj, "rx_capacity", 1, MAX_BYTES, &port->rx_capacity) ||
          !number(obj, "idle_gap_ms", 1, 1000, &port->idle_gap_ms) ||
          !address(obj, "rx_address", "%IB", &port->rx_start) ||
          !address(obj, "rx_length_address", "%IW", &port->rx_length) ||
          !address(obj, "rx_sequence_address", "%IW", &port->rx_sequence) ||
          port->rx_capacity > args.buffer_size - port->rx_start ||
          (port->status >= port->rx_start && port->status < port->rx_start + port->rx_capacity) ||
          port->rx_length == port->rx_sequence || port->rx_length == port->tx_sequence ||
          port->rx_sequence == port->tx_sequence)))
        return false;
    memcpy(port->device, device, strlen(device) + 1);
    port->parity = parity[0];
    return true;
}

static bool overlaps(int a, int an, int b, int bn)
{
    return a < b + bn && b < a + an;
}

static bool conflicts(const serial_port_t *a, const serial_port_t *b)
{
    int aw[] = {a->tx_sequence, a->rx_length, a->rx_sequence};
    int bw[] = {b->tx_sequence, b->rx_length, b->rx_sequence};
    int an = a->rx_enabled ? 3 : 1;
    int bn = b->rx_enabled ? 3 : 1;
    for (int i = 0; i < an; i++)
        for (int j = 0; j < bn; j++)
            if (aw[i] == bw[j])
                return true;
    return strcmp(a->device, b->device) == 0 ||
           (a->rx_enabled && b->rx_enabled &&
            overlaps(a->rx_start, a->rx_capacity, b->rx_start, b->rx_capacity)) ||
           (b->rx_enabled && overlaps(a->status, 1, b->rx_start, b->rx_capacity)) ||
           (a->rx_enabled && overlaps(b->status, 1, a->rx_start, a->rx_capacity)) ||
           a->status == b->status ||
           overlaps(a->tx_start, a->tx_capacity, b->tx_start, b->tx_capacity) ||
           a->tx_length == b->tx_length ||
           (a->tx_trigger == b->tx_trigger && a->tx_bit == b->tx_bit);
}

int init(void *runtime_args)
{
    if (!runtime_args)
        return -1;
    args = *(plugin_runtime_args_t *)runtime_args;
    if (!plugin_logger_init(&logger, "SERIAL", &args))
        return -1;
    if (!args.image_lock || !args.image_unlock || !args.journal_write_byte ||
        !args.journal_write_int || !args.byte_output || !args.int_output || !args.bool_output ||
        !args.byte_input || !args.int_input)
    {
        plugin_logger_error(&logger, "Required runtime buffer API is unavailable");
        return -1;
    }
    port_count = 0;
    const char *config_path = args.plugin_specific_config_file_path;
    if (!config_path[0])
    {
        plugin_logger_info(&logger, "No serial config provided; skipping serial initialization");
        return 0;
    }
    FILE *file = fopen(config_path, "rb");
    if (!file)
    {
        if (errno == ENOENT)
        {
            plugin_logger_info(&logger,
                               "Serial config file %s not found; skipping serial initialization",
                               config_path);
            return 0;
        }
        plugin_logger_error(&logger, "Cannot open serial config %s: %s", config_path,
                            strerror(errno));
        return -1;
    }
    char config[32769];
    size_t size = fread(config, 1, sizeof(config) - 1, file);
    bool valid  = !ferror(file) && feof(file);
    if (fclose(file) != 0)
        valid = false;
    config[size]       = '\0';
    cJSON *root        = valid ? cJSON_ParseWithOpts(config, NULL, true) : NULL;
    const cJSON *array = cJSON_GetObjectItemCaseSensitive(root, "ports");
    int count          = cJSON_GetArraySize(array);
    valid              = root && cJSON_IsArray(array) && count > 0 && count <= MAX_PORTS;
    for (int i = 0; valid && i < count; i++)
    {
        memset(&ports[i], 0, sizeof(ports[i]));
        atomic_init(&ports[i].connected, false);
        atomic_init(&ports[i].rx_frames, 0);
        atomic_init(&ports[i].tx_frames, 0);
        atomic_init(&ports[i].errors, 0);
        valid = parse_port(cJSON_GetArrayItem(array, i), &ports[i]);
        for (int j = 0; valid && j < i; j++)
            valid = !conflicts(&ports[i], &ports[j]);
    }
    cJSON_Delete(root);
    if (!valid)
    {
        plugin_logger_error(&logger,
                            "Invalid serial config: check parameters, buffer ranges and overlaps");
        return -1;
    }
    port_count = count;
    for (int i = 0; i < port_count; i++)
        if (!ports[i].rx_enabled)
            plugin_logger_warn(&logger,
                               "%s: RX is disabled because all RX mapping fields are missing",
                               ports[i].device);
    plugin_logger_info(&logger, "Serial config loaded successfully");
    return 0;
}

static void set_status(serial_port_t *port, int status)
{
    if (args.journal_write_byte(3, port->status, status) != 0)
        plugin_logger_error(&logger, "%s: status journal is full", port->device);
}

static int open_port(serial_port_t *port)
{
    int fd = open(port->device, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0)
        return -1;
    struct termios settings;
    if (tcgetattr(fd, &settings) != 0)
        goto failed;
    cfmakeraw(&settings);
    settings.c_iflag &= ~(IXON | IXOFF | IXANY | INPCK | IGNPAR | PARMRK);
    settings.c_cflag &= ~(CSIZE | PARENB | PARODD | CSTOPB);
#ifdef CMSPAR
    settings.c_cflag &= ~CMSPAR;
#endif
#ifdef CRTSCTS
    settings.c_cflag &= ~CRTSCTS;
#endif
    settings.c_cflag |= CLOCAL | CREAD | (port->data_bits == 7 ? CS7 : CS8);
    if (port->stop_bits == 2)
        settings.c_cflag |= CSTOPB;
    if (port->parity != 'N')
    {
        settings.c_cflag |= PARENB;
        settings.c_iflag |= INPCK;
        if (port->parity == 'O')
            settings.c_cflag |= PARODD;
    }
    settings.c_cc[VMIN]  = 0;
    settings.c_cc[VTIME] = 0;
    if (cfsetispeed(&settings, port->speed) != 0 || cfsetospeed(&settings, port->speed) != 0 ||
        tcsetattr(fd, TCSANOW, &settings) != 0)
        goto failed;
    if (tcflush(fd, TCIOFLUSH) != 0)
        goto failed;
    return fd;
failed:
{
    int error = errno;
    if (close(fd) != 0)
        plugin_logger_error(&logger, "%s: close failed: %s", port->device, strerror(errno));
    errno = error;
    return -1;
}
}

static bool publish_rx(serial_port_t *port, const unsigned char *data, int length)
{
    for (int i = 0; i < length; i++)
        if (args.journal_write_byte(3, port->rx_start + i, data[i]) != 0)
            goto failed;
    if (args.journal_write_int(5, port->rx_length, length) != 0 ||
        args.journal_write_int(5, port->rx_sequence,
                               (atomic_load(&port->rx_frames) + 1) & 0xffff) != 0)
        goto failed;
    atomic_fetch_add(&port->rx_frames, 1);
    return true;
failed:
    atomic_fetch_add(&port->errors, 1);
    set_status(port, 3);
    plugin_logger_error(&logger, "%s: RX journal is full; frame was not completed", port->device);
    return false;
}

static bool snapshot_tx(serial_port_t *port, bool *previous, unsigned char *data, int *length)
{
    bool send = false, mapped = true;
    args.image_lock();
    IEC_BOOL *trigger = args.bool_output[port->tx_trigger][port->tx_bit];
    IEC_UINT *size    = args.int_output[port->tx_length];
    if (!trigger || !size)
        mapped = false;
    else
    {
        bool high = *trigger != 0;
        send      = high && !*previous;
        *previous = high;
        if (send)
        {
            *length = *size;
            if (*length > 0 && *length <= port->tx_capacity)
                for (int i = 0; i < *length; i++)
                {
                    IEC_BYTE *byte = args.byte_output[port->tx_start + i];
                    if (!byte)
                    {
                        mapped = false;
                        break;
                    }
                    data[i] = *byte;
                }
        }
    }
    args.image_unlock();
    if (send && (!mapped || *length <= 0 || *length > port->tx_capacity))
    {
        atomic_fetch_add(&port->errors, 1);
        set_status(port, 2);
        plugin_logger_error(&logger, "%s: invalid TX length or unmapped TX bytes", port->device);
        return false;
    }
    return send;
}

static bool send_bytes(serial_port_t *port, int fd, const unsigned char *data, int length)
{
    int offset        = 0;
    uint64_t deadline = now_ms() + (uint64_t)port->tx_timeout_ms;
    while (atomic_load(&running) && offset < length)
    {
        if (now_ms() >= deadline)
        {
            errno = ETIMEDOUT;
            return false;
        }
        ssize_t written = write(fd, data + offset, (size_t)(length - offset));
        if (written > 0)
            offset += (int)written;
        else if (written < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)
            return false;
        else
        {
            struct pollfd pfd = {fd, POLLOUT, 0};
            int result        = poll(&pfd, 1, 10);
            if ((result < 0 && errno != EINTR) || (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)))
            {
                if (result >= 0)
                    errno = EIO;
                return false;
            }
        }
    }
    if (!atomic_load(&running))
    {
        errno = ECANCELED;
        return false;
    }
    return true;
}

static void *serial_worker(void *context)
{
    serial_port_t *port = context;
    int fd = -1, rx_size = 0;
    unsigned char rx[MAX_BYTES], tx[MAX_BYTES];
    bool previous_trigger = false;
    uint64_t last_rx = 0, retry_at = 0;
    while (atomic_load(&running))
    {
        if (fd < 0)
        {
            if (now_ms() < retry_at)
            {
                struct timespec delay = {0, 10000000};
                nanosleep(&delay, NULL);
                continue;
            }
            fd = open_port(port);
            if (fd < 0)
            {
                atomic_fetch_add(&port->errors, 1);
                set_status(port, 1);
                plugin_logger_error(&logger, "%s: open/configure failed: %s", port->device,
                                    strerror(errno));
                retry_at = now_ms() + 1000;
                continue;
            }
            atomic_store(&port->connected, true);
            set_status(port, 0);
            plugin_logger_info(&logger, "%s: serial port connected", port->device);
        }

        struct pollfd pfd = {fd, port->rx_enabled ? POLLIN : 0, 0};
        int wait_ms       = port->rx_enabled && port->idle_gap_ms < 5 ? port->idle_gap_ms : 5;
        int result        = poll(&pfd, 1, wait_ms);
        if ((result < 0 && errno != EINTR) || (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)))
            goto disconnected;
        if (port->rx_enabled && rx_size && now_ms() - last_rx >= (uint64_t)port->idle_gap_ms)
        {
            if (publish_rx(port, rx, rx_size))
                set_status(port, 0);
            rx_size = 0;
        }
        if (port->rx_enabled && (pfd.revents & POLLIN))
        {
            ssize_t received = read(fd, rx + rx_size, (size_t)(port->rx_capacity - rx_size));
            if (received < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)
                goto disconnected;
            if (received > 0)
            {
                rx_size += (int)received;
                last_rx = now_ms();
            }
        }
        if (port->rx_enabled && rx_size &&
            (rx_size == port->rx_capacity || now_ms() - last_rx >= (uint64_t)port->idle_gap_ms))
        {
            if (publish_rx(port, rx, rx_size))
                set_status(port, 0);
            rx_size = 0;
        }
        int tx_size = 0;
        if (snapshot_tx(port, &previous_trigger, tx, &tx_size))
        {
            if (!send_bytes(port, fd, tx, tx_size))
            {
                plugin_logger_error(&logger, "%s: TX failed: %s", port->device, strerror(errno));
                goto disconnected;
            }
            unsigned sequence = atomic_load(&port->tx_frames) + 1;
            if (args.journal_write_int(5, port->tx_sequence, sequence & 0xffff) != 0)
            {
                atomic_fetch_add(&port->errors, 1);
                set_status(port, 3);
                plugin_logger_error(&logger, "%s: TX completion journal is full", port->device);
            }
            else
            {
                atomic_fetch_add(&port->tx_frames, 1);
                set_status(port, 0);
            }
        }
        continue;
    disconnected:
        atomic_fetch_add(&port->errors, 1);
        atomic_store(&port->connected, false);
        set_status(port, 1);
        plugin_logger_error(&logger, "%s: serial I/O failed; reconnecting", port->device);
        if (close(fd) != 0)
            plugin_logger_error(&logger, "%s: close failed: %s", port->device, strerror(errno));
        fd       = -1;
        rx_size  = 0;
        retry_at = now_ms() + 1000;
    }
    atomic_store(&port->connected, false);
    if (fd >= 0 && close(fd) != 0)
        plugin_logger_error(&logger, "%s: close failed: %s", port->device, strerror(errno));
    set_status(port, 1);
    return NULL;
}

void stop_loop(void)
{
    atomic_store(&running, false);
    for (int i = 0; i < port_count; i++)
        if (ports[i].started)
        {
            int error = pthread_join(ports[i].thread, NULL);
            if (error)
                plugin_logger_error(&logger, "%s: worker join failed: %s", ports[i].device,
                                    strerror(error));
            else
                ports[i].started = false;
        }
}

int start_loop(void)
{
    if (atomic_load(&running))
        return 0;
    for (int i = 0; i < port_count; i++)
        if (ports[i].started)
        {
            plugin_logger_error(&logger, "Previous serial worker has not stopped");
            return -1;
        }
    atomic_store(&running, true);
    for (int i = 0; i < port_count; i++)
    {
        bool mapped = true;
        args.image_lock();
        mapped = args.int_output[ports[i].tx_length] &&
                 args.bool_output[ports[i].tx_trigger][ports[i].tx_bit] &&
                 args.int_input[ports[i].tx_sequence] && args.byte_input[ports[i].status];
        if (mapped && ports[i].rx_enabled)
            mapped = args.int_input[ports[i].rx_length] && args.int_input[ports[i].rx_sequence];
        for (int j = 0; mapped && j < ports[i].tx_capacity; j++)
            mapped = args.byte_output[ports[i].tx_start + j] != NULL;
        for (int j = 0; mapped && ports[i].rx_enabled && j < ports[i].rx_capacity; j++)
            mapped = args.byte_input[ports[i].rx_start + j] != NULL;
        args.image_unlock();
        if (!mapped)
        {
            plugin_logger_error(
                &logger, "%s: declare the complete RX/TX buffers and metadata as located variables",
                ports[i].device);
            stop_loop();
            return -1;
        }
        atomic_store(&ports[i].rx_frames, 0);
        atomic_store(&ports[i].tx_frames, 0);
        if ((ports[i].rx_enabled &&
             (args.journal_write_int(5, ports[i].rx_length, 0) != 0 ||
              args.journal_write_int(5, ports[i].rx_sequence, 0) != 0)) ||
            args.journal_write_int(5, ports[i].tx_sequence, 0) != 0)
        {
            plugin_logger_error(&logger, "%s: cannot reset serial metadata", ports[i].device);
            stop_loop();
            return -1;
        }
        int error = pthread_create(&ports[i].thread, NULL, serial_worker, &ports[i]);
        if (error)
        {
            plugin_logger_error(&logger, "%s: cannot start worker: %s", ports[i].device,
                                strerror(error));
            stop_loop();
            return -1;
        }
        ports[i].started = true;
    }
    return 0;
}

void cycle_start(void) {}
void cycle_end(void) {}
void cleanup(void)
{
    stop_loop();
}

int get_stats(char *out, size_t out_size)
{
    /* The runtime reserves 1024 bytes per plugin, including all eight ports. */
    cJSON *root   = cJSON_CreateObject();
    cJSON *fields = cJSON_AddArrayToObject(root, "fields");
    bool ok       = root && fields && cJSON_AddStringToObject(root, "label", "Serial");
    for (int i = 0; ok && i < port_count; i++)
    {
        char label[24], value[96];
        int label_size = snprintf(label, sizeof(label), "Port %d", i + 1);
        int value_size = snprintf(value, sizeof(value), "%s RX:%u TX:%u ERR:%u",
                                  atomic_load(&ports[i].connected) ? "UP" : "DOWN",
                                  atomic_load(&ports[i].rx_frames),
                                  atomic_load(&ports[i].tx_frames), atomic_load(&ports[i].errors));
        if (label_size < 0 || label_size >= (int)sizeof(label) || value_size < 0 ||
            value_size >= (int)sizeof(value))
        {
            ok = false;
            break;
        }
        cJSON *field = cJSON_CreateObject();
        if (!field)
        {
            ok = false;
            break;
        }
        if (!cJSON_AddItemToArray(fields, field))
        {
            cJSON_Delete(field);
            ok = false;
            break;
        }
        ok = cJSON_AddStringToObject(field, "label", label) &&
             cJSON_AddStringToObject(field, "value", value);
    }
    if (!out || out_size > INT_MAX || out_size == 0)
        ok = false;
    if (ok)
        ok = cJSON_PrintPreallocated(root, out, (int)out_size, false);
    cJSON_Delete(root);
    return ok ? 0 : -1;
}
