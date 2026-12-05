// ------------------------------------------------------------------------------------------------------------------------
// thermia-log: the Thermia's values, a CSV line every INTERVAL - to look back at what the heat pump did: what it ran (heating, hot water,
// the pool), how hard (the compressor's gear and speed), what it fed out and got back (the condenser out and in), what it took from the
// ground (the brine in and out), against the outdoor temperature. Read-only: modbus TCP, a connection for each line, alongside anything
// else talking to it (thermia-caleon).
//
// A file a day: <DIRECTORY>/thermia-YYYYMMDD.csv (the local date), a header of the register names, then a line each INTERVAL (on the
// clock: 30 = at :00 and :30): the local time, the unix time, then each register's value - scaled (°C, %, bar), bits 0/1, empty where a
// read failed. An absent sensor reads 200.0. The hours counters are two registers each: hours = Msb * 65536 + Lsb. Should the day's file
// have a different header (REGISTERS changed), the lines go to thermia-YYYYMMDD-HHMMSS.csv instead.
// Each line is published too, for the archiver and the house console: <TOPIC>, retained (a subscriber has the latest at once),
// {"ts":<unix time>,"<register>":<value or null>,...,"alarms":["<description>",...],"alarmClasses":"C"}: with the alarms on (every
// alarm register the model has, as thermia-status reads them: the classes by letter, the rest by description, less a trailing
// " alarm"); null where they couldn't be read. The alarms are in the message only, not the CSV.
//
// Settings by environment (systemd: /etc/default/thermia-log), the defaults:
//   THERMIA_ADDRESS=192.168.0.106 THERMIA_MODEL=mega INTERVAL=30 DIRECTORY=/var/log/thermia (DIRECTORY=none: published only)
//   BROKER=localhost BROKER_PORT=1883 TOPIC=thermia/values (BROKER=none: the files only)
//   REGISTERS= (register names, separated by spaces or commas: in place of the list below)
// ------------------------------------------------------------------------------------------------------------------------

#include <errno.h>
#include <mosquitto.h>
#include <signal.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "common_thermia.h"

// ------------------------------------------------------------------------------------------------------------------------
// ------------------------------------------------------------------------------------------------------------------------

#define REGISTERS_MAXIMUM 128
#define FAILURES_MAXIMUM 3 // reads failing in a row: the connection's gone, the line's dropped
#define RETRY_SECONDS 3    // the Thermia not reached: once more after this, then the line's dropped

static const char *const DEFAULT_REGISTERS[] = {
    // what it's running (3 hot water, 4 heating, 6 pool, 7 legionella, 99 none, ...: see thermia-status) and where the heat goes
    "valueHeatpumpCurrentlyRunningFirstPrioritisedDemand",
    "valueHeatpumpCurrentlyRunningSecondPrioritisedDemand",
    "valueHeatpumpCurrentlyRunningThirdPrioritisedDemand",
    "valueHeatpumpQueuedDemandFirstPriority", // what waits behind it
    "valueHeatpumpQueuedDemandSecondPriority",
    "valueHeatpumpQueuedDemandThirdPriority",
    "valueHeatpumpQueuedDemandFourthPriority",
    "valueHeatpumpQueuedDemandFifthPriority",
    "setHeatpumpOperationalMode", // 1 off, 2 standby, 3 on/auto
    "valueHeatpumpComfortMode",   // smart grid: 4 normal
    "statusPoolDirectionalValvePosition",
    "statusHeatingSystemCirculationPumpControl",
    // temperatures
    "valueHeatpumpOutdoorTemperature",
    "valueHeatingSystemSupplyLineCalculatedSetPoint",
    "valueHeatingSystemSupplyLineTemperature",
    "valueHeatpumpCondenserOutTemperature", // the feed out of the heat pump, and back in: what it delivers
    "valueHeatpumpCondenserInTemperature",
    "valueHeatpumpBrineInTemperature", // the ground loop in, and out (colder): what it takes from the ground
    "valueHeatpumpBrineOutTemperature",
    "valueHeatpumpDischargePipeTemperature",
    "valueTapwaterTopTemperature",
    "valueTapwaterLowerTemperature",
    "valuePoolSupplyLineTemperature",
    "valuePoolReturnLineTemperature", // not a temperature here: the pool's request (see thermia-status)
    // the compressor, the pumps, the additional heater
    "statusHeatpumpCompressorControl",
    "statusHeatpumpOkToStart",
    "statusHeatpumpStopping",
    "valueHeatpumpCompressorTemporarilyBlocked",
    "statusHeatpumpCompressorUnableToSpeedUp",
    "valueHeatpumpCompressorAvailableGears",
    "valueHeatpumpCompressorCurrentGear",
    "valueHeatpumpCompressorSpeedRpm",
    "valueHeatpumpCompressorSpeedPercent",
    "statusHeatpumpCondenserPumpOnOff",
    "valueHeatpumpCondenserCirculationPumpSpeed",
    "statusHeatpumpBrinePumpOnOff",
    "valueHeatpumpBrineCirculationPumpSpeed",
    "enableHeatpumpExternalAdditionalHeater",
    "statusHeatpumpExternalAdditionalHeaterActive",
    "valueHeatpumpExternalAdditionalHeaterCurrentDemand",
    // the refrigerant circuit
    "valueHeatpumpHighPressureSidePressure",
    "valueHeatpumpLowPressureSidePressure",
    "valueHeatpumpSuperheatTemperature",
    "valueHeatpumpSubCoolingTemperature",
    "valueHeatpumpSuctionGasTemperature",
    "valueHeatpumpLiquidLineTemperature",
    // the services: enabled, and their set points (as thermia-status shows them)
    "enableHeatpumpHeat",
    "statusHeatingSeasonWinterActive",
    "valueHeatingRoomTemperatureSensor",
    "enableHeatpumpTapWater",
    "valueTapwaterWeightedTemperature",
    "setTapwaterStartTemperature",
    "setTapwaterStopTemperature",
    "enablePoolPool",
    "statusPoolCirculationPumpControl",
    "statusPoolExternalStop",
    "setPoolReturnTempFromPoolToHeatExchanger",
    "setPoolHysteresis",
    "alarmHeatpumpSum",
    // its control: the wheel (thermia-caleon's), the degree minutes, the gears
    "setHeatingComfortWheelSetting",
    "valueHeatingSeasonIntegralValue",
    "valueHeatingDesiredGear",
    "valueHeatpumpMaximumGearCurrentlyRequested",
    // the counters
    "valueHeatpumpCompressorOperatingHoursMsb",
    "valueHeatpumpCompressorOperatingHoursLsb",
    "valueTapwaterOperatingHoursMsb",
    "valueTapwaterOperatingHoursLsb",
    "valueHeatpumpExternalAdditionalHeaterOperatingHoursMsb",
    "valueHeatpumpExternalAdditionalHeaterOperatingHoursLsb",
};

static struct {
    const char *thermia_address, *directory, *broker, *topic;
    model_t thermia_model;
    int interval, broker_port;
} g_cfg;

static const char *g_registers[REGISTERS_MAXIMUM];
static char g_values[REGISTERS_MAXIMUM][32]; // the latest: each register's value as text, empty where its read failed
static int g_register_count = 0;
static char *g_header = NULL; // once the registers are checked, at the first connection
static char g_day[16] = "", g_path[512] = "";
static char g_alarms[4096] = "", g_alarm_classes[16] = ""; // the alarms on: a JSON array's items, and the classes' letters
static bool g_alarms_ok = false;
static volatile sig_atomic_t g_stop = 0;
static struct mosquitto *g_mosq = NULL;

// ------------------------------------------------------------------------------------------------------------------------
// ------------------------------------------------------------------------------------------------------------------------

__attribute__((format(printf, 1, 2))) static void log_line(const char *fmt, ...) {
    char when[32];
    const time_t now = time(NULL);
    strftime(when, sizeof(when), "%Y-%m-%d %H:%M:%S", localtime(&now));
    printf("%s  ", when);
    va_list ap;
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
    printf("\n");
}

static const char *env_string(const char *name, const char *fallback) {
    const char *v = getenv(name);
    return v != NULL && *v != '\0' ? v : fallback;
}

static void configure(void) {
    g_cfg.thermia_address = env_string("THERMIA_ADDRESS", "192.168.0.106");
    g_cfg.thermia_model = strcmp(env_string("THERMIA_MODEL", "mega"), "inverter") == 0 ? MODEL_INVERTER : MODEL_MEGA;
    g_cfg.directory = env_string("DIRECTORY", "/var/log/thermia");
    g_cfg.broker = env_string("BROKER", "localhost");
    g_cfg.broker_port = atoi(env_string("BROKER_PORT", "1883"));
    g_cfg.topic = env_string("TOPIC", "thermia/values");
    g_cfg.interval = atoi(env_string("INTERVAL", "30"));
    if (g_cfg.interval < 5)
        g_cfg.interval = 5;

    const char *list = getenv("REGISTERS");
    if (list != NULL && *list != '\0') {
        char *copy = strdup(list); // kept: the names point into it
        for (char *name = strtok(copy, " ,\t\n"); name != NULL && g_register_count < REGISTERS_MAXIMUM; name = strtok(NULL, " ,\t\n"))
            g_registers[g_register_count++] = name;
    } else
        for (size_t i = 0; i < sizeof(DEFAULT_REGISTERS) / sizeof(DEFAULT_REGISTERS[0]); i++)
            g_registers[g_register_count++] = DEFAULT_REGISTERS[i];
}

static bool starts_with(const char *s, const char *prefix) { return strncmp(s, prefix, strlen(prefix)) == 0; }
static bool ends_with(const char *s, const char *suffix) {
    const size_t n = strlen(s), m = strlen(suffix);
    return n >= m && strcmp(s + n - m, suffix) == 0;
}
// the register table's names: enable* coils, status* and alarm* input bits; value* input and set* holding registers
static bool is_bit(const char *name) { return starts_with(name, "enable") || starts_with(name, "status") || starts_with(name, "alarm"); }

// ------------------------------------------------------------------------------------------------------------------------
// ------------------------------------------------------------------------------------------------------------------------

// at the first connection (the model known): drop what the table hasn't or the model doesn't support, then the header
static void settle_registers(void) {
    int kept = 0;
    size_t size = sizeof("time,ts");
    for (int i = 0; i < g_register_count; i++) {
        if (!thermia_register_supported(g_registers[i])) {
            log_line("register '%s': not known, or not supported by the model - left out", g_registers[i]);
            continue;
        }
        g_registers[kept++] = g_registers[i];
        size += strlen(g_registers[i]) + 1;
    }
    g_register_count = kept;
    g_header = malloc(size);
    if (g_header == NULL) {
        fprintf(stderr, "out of memory\n");
        exit(1);
    }
    strcpy(g_header, "time,ts");
    for (int i = 0; i < g_register_count; i++) {
        strcat(g_header, ",");
        strcat(g_header, g_registers[i]);
    }
}

static void read_value(const char *name, char *out, size_t size, bool *ok) {
    out[0] = '\0';
    if (is_bit(name)) {
        bool bit;
        if ((*ok = thermia_modbus_read_register_bit(name, &bit)))
            snprintf(out, size, "%d", bit ? 1 : 0);
        return;
    }
    int raw;
    if (!(*ok = thermia_modbus_read_register_int(name, &raw)))
        return;
    const int scale = thermia_register_scale(name);
    if (ends_with(name, "Lsb")) // the low half of a 32-bit counter: unsigned
        snprintf(out, size, "%d", raw & 0xFFFF);
    else if (scale > 1)
        snprintf(out, size, "%.*f", scale >= 100 ? 2 : 1, (double)raw / scale);
    else
        snprintf(out, size, "%d", raw);
}

// a string into JSON (quoted), escaped
static void json_string(char *out, size_t size, const char *text) {
    size_t used = 0;
    if (used + 1 < size)
        out[used++] = '"';
    for (const char *c = text; *c && used + 3 < size; c++) {
        if (*c == '"' || *c == '\\')
            out[used++] = '\\';
        out[used++] = (*c >= 0 && *c < 0x20) ? ' ' : *c;
    }
    if (used + 1 < size)
        out[used++] = '"';
    out[used < size ? used : size - 1] = '\0';
}

// every alarm the model has, those on, as thermia-status reads them: the classes by letter (alarmHeatpumpClassA..), the rest by
// description less a trailing " alarm"; false if a read failed
static bool read_alarms(void) {
    g_alarms[0] = '\0';
    g_alarm_classes[0] = '\0';
    for (int i = 0; i < thermia_register_count(); i++) {
        const char *name = thermia_register_name(i);
        if (name == NULL || strncmp(name, "alarm", 5) != 0 || strcmp(name, "alarmHeatpumpSum") == 0 || !thermia_register_supported(name))
            continue;
        bool on;
        if (!thermia_modbus_read_register_bit(name, &on))
            return false;
        if (!on)
            continue;
        if (strncmp(name, "alarmHeatpumpClass", 18) == 0) {
            const size_t length = strlen(g_alarm_classes);
            if (length < sizeof(g_alarm_classes) - 1)
                g_alarm_classes[length] = name[18], g_alarm_classes[length + 1] = '\0';
            continue;
        }
        char description[256], quoted[300];
        snprintf(description, sizeof(description), "%s", thermia_register_description(name));
        const size_t length = strlen(description);
        if (length > 6 && strcmp(description + length - 6, " alarm") == 0)
            description[length - 6] = '\0';
        json_string(quoted, sizeof(quoted), description);
        const size_t used = strlen(g_alarms);
        snprintf(g_alarms + used, sizeof(g_alarms) - used, "%s%s", used ? "," : "", quoted);
    }
    return true;
}

// each register into g_values; false if the Thermia can't be reached or the connection goes
static bool sample(void) {
    if (!thermia_modbus_open(g_cfg.thermia_address, 502, g_cfg.thermia_model)) {
        sleep(RETRY_SECONDS);
        if (g_stop || !thermia_modbus_open(g_cfg.thermia_address, 502, g_cfg.thermia_model))
            return false;
    }
    if (g_header == NULL)
        settle_registers();

    int failures = 0;
    for (int i = 0; i < g_register_count && failures < FAILURES_MAXIMUM; i++) {
        bool ok;
        read_value(g_registers[i], g_values[i], sizeof(g_values[i]), &ok);
        failures = ok ? 0 : failures + 1;
    }
    g_alarms_ok = failures < FAILURES_MAXIMUM && read_alarms();
    thermia_modbus_close();
    return failures < FAILURES_MAXIMUM;
}

// the CSV line: the local time, the unix time, each value (empty where a read failed)
static bool format_line(char *line, size_t size, time_t now) {
    char when[32];
    strftime(when, sizeof(when), "%Y-%m-%d %H:%M:%S", localtime(&now));
    size_t used = (size_t)snprintf(line, size, "%s,%lld", when, (long long)now);
    for (int i = 0; i < g_register_count && used < size; i++)
        used += (size_t)snprintf(line + used, size - used, ",%s", g_values[i]);
    return used < size;
}

// the JSON message: {"ts":<unix time>,"<register>":<value, or null where a read failed>,...}
static bool format_json(char *json, size_t size, time_t now) {
    size_t used = (size_t)snprintf(json, size, "{\"ts\":%lld", (long long)now);
    for (int i = 0; i < g_register_count && used < size; i++)
        used += (size_t)snprintf(json + used, size - used, ",\"%s\":%s", g_registers[i], g_values[i][0] != '\0' ? g_values[i] : "null");
    if (used < size) {
        if (g_alarms_ok)
            used += (size_t)snprintf(json + used, size - used, ",\"alarms\":[%s],\"alarmClasses\":\"%s\"}", g_alarms, g_alarm_classes);
        else
            used += (size_t)snprintf(json + used, size - used, ",\"alarms\":null,\"alarmClasses\":null}");
    }
    return used < size;
}

// ------------------------------------------------------------------------------------------------------------------------
// ------------------------------------------------------------------------------------------------------------------------

// does the file start with this header (or is it new: no file, or empty)
static bool header_fits(const char *path) {
    FILE *f = fopen(path, "r");
    if (f == NULL)
        return true;
    char *first = NULL;
    size_t capacity = 0;
    const ssize_t n = getline(&first, &capacity, f);
    fclose(f);
    bool fits = n <= 0;
    if (n > 0) {
        first[strcspn(first, "\r\n")] = '\0';
        fits = strcmp(first, g_header) == 0;
    }
    free(first);
    return fits;
}

static bool write_line(const char *line, time_t now) {
    struct tm tm;
    localtime_r(&now, &tm);
    char day[16];
    strftime(day, sizeof(day), "%Y%m%d", &tm);
    if (strcmp(day, g_day) != 0) { // the first line, or a new day: which file
        snprintf(g_path, sizeof(g_path), "%s/thermia-%s.csv", g_cfg.directory, day);
        if (!header_fits(g_path)) {
            char hms[16];
            strftime(hms, sizeof(hms), "%H%M%S", &tm);
            snprintf(g_path, sizeof(g_path), "%s/thermia-%s-%s.csv", g_cfg.directory, day, hms);
        }
        snprintf(g_day, sizeof(g_day), "%s", day);
        log_line("writing to %s", g_path);
    }
    struct stat st;
    const bool fresh = stat(g_path, &st) != 0 || st.st_size == 0;
    FILE *f = fopen(g_path, "a");
    if (f == NULL) {
        log_line("can't write %s: %s", g_path, strerror(errno));
        return false;
    }
    if (fresh)
        fprintf(f, "%s\n", g_header);
    fprintf(f, "%s\n", line);
    return fclose(f) == 0;
}

// ------------------------------------------------------------------------------------------------------------------------
// ------------------------------------------------------------------------------------------------------------------------

// the broker: libmosquitto's own thread connects, and reconnects whenever it's lost; a line when it's lost and when it's back

static void on_connect(struct mosquitto *mosq, void *userdata, int rc) {
    (void)mosq;
    (void)userdata;
    if (rc == 0)
        log_line("mqtt: connected to %s:%d, publishing %s", g_cfg.broker, g_cfg.broker_port, g_cfg.topic);
    else
        log_line("mqtt: connection refused: %s", mosquitto_connack_string(rc));
}

static void on_disconnect(struct mosquitto *mosq, void *userdata, int rc) {
    (void)mosq;
    (void)userdata;
    if (rc != 0 && !g_stop)
        log_line("mqtt: connection to %s:%d lost, reconnecting", g_cfg.broker, g_cfg.broker_port);
}

static void mqtt_start(void) {
    if (strcmp(g_cfg.broker, "none") == 0)
        return;
    mosquitto_lib_init();
    g_mosq = mosquitto_new(NULL, true, NULL);
    if (g_mosq == NULL) {
        log_line("mqtt: can't create a client - the files only");
        return;
    }
    mosquitto_connect_callback_set(g_mosq, on_connect);
    mosquitto_disconnect_callback_set(g_mosq, on_disconnect);
    mosquitto_reconnect_delay_set(g_mosq, 5, 60, false);
    if (mosquitto_connect_async(g_mosq, g_cfg.broker, g_cfg.broker_port, 60) != MOSQ_ERR_SUCCESS)
        log_line("mqtt: can't connect to %s:%d yet, retrying", g_cfg.broker, g_cfg.broker_port);
    if (mosquitto_loop_start(g_mosq) != MOSQ_ERR_SUCCESS) {
        log_line("mqtt: can't start its thread - the files only");
        mosquitto_destroy(g_mosq);
        g_mosq = NULL;
    }
}

static void mqtt_publish(const char *json) {
    if (g_mosq != NULL)
        mosquitto_publish(g_mosq, NULL, g_cfg.topic, (int)strlen(json), json, 0, true); // not connected: dropped
}

static void mqtt_stop(void) {
    if (g_mosq == NULL)
        return;
    mosquitto_disconnect(g_mosq);
    mosquitto_loop_stop(g_mosq, false);
    mosquitto_destroy(g_mosq);
    mosquitto_lib_cleanup();
}

// ------------------------------------------------------------------------------------------------------------------------
// ------------------------------------------------------------------------------------------------------------------------

static void on_signal(int sig) {
    (void)sig;
    g_stop = 1;
}

int main(void) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    configure();
    thermia_modbus_quiet(true);
    const bool files = strcmp(g_cfg.directory, "none") != 0;
    if (files && mkdir(g_cfg.directory, 0755) != 0 && errno != EEXIST) {
        fprintf(stderr, "%s: %s\n", g_cfg.directory, strerror(errno));
        return 1;
    }

    struct sigaction sa = {.sa_handler = on_signal};
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGHUP, &sa, NULL);

    log_line("thermia-log: the Thermia %s (%s), %d registers every %ds, to %s%s and %s", g_cfg.thermia_address,
             g_cfg.thermia_model == MODEL_INVERTER ? "inverter" : "mega", g_register_count, g_cfg.interval, files ? g_cfg.directory : "no files",
             files ? "/thermia-YYYYMMDD.csv" : "", strcmp(g_cfg.broker, "none") == 0 ? "no broker" : g_cfg.topic);
    mqtt_start();

    static char line[16384], json[16384];
    time_t lost_at = 0; // when the Thermia stopped answering (0: it answers)
    while (!g_stop) {
        const time_t now = time(NULL), next = (now / g_cfg.interval + 1) * g_cfg.interval;
        while (!g_stop && time(NULL) < next)
            sleep(1);
        if (g_stop)
            break;
        if (sample()) {
            if (lost_at != 0)
                log_line("the Thermia answers again, after %lds", (long)(next - lost_at));
            lost_at = 0;
            if (files && format_line(line, sizeof(line), next))
                write_line(line, next);
            if (format_json(json, sizeof(json), next))
                mqtt_publish(json);
        } else if (lost_at == 0) {
            lost_at = next;
            log_line("the Thermia can't be read - lines dropped until it can");
        }
    }
    log_line("stopping");
    mqtt_stop();
    return 0;
}
