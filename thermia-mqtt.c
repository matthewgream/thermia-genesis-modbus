// ------------------------------------------------------------------------------------------------------------------------
// thermia-mqtt: the Thermia's bridge to MQTT - its values every INTERVAL (and its requests: see below), and a CSV line of them, to look
// back at what the heat pump did: what it ran (heating, hot water,
// the pool), how hard (the compressor's gear and speed), what it fed out and got back (the condenser out and in), what it took from the
// ground (the brine in and out), against the outdoor temperature. Modbus TCP, a connection for each line (and each request), alongside
// anything else talking to it (thermia-caleon).
//
// A file a day: <DIRECTORY>/thermia-YYYYMMDD.csv (the local date), a header of the register names, then a line each INTERVAL (on the
// clock: 30 = at :00 and :30): the local time, the unix time, then each register's value - scaled (°C, %, bar), bits 0/1, empty where a
// read failed. An absent sensor reads 200.0. The hours counters are two registers each: hours = Msb * 65536 + Lsb. Should the day's file
// have a different header (REGISTERS changed), the lines go to thermia-YYYYMMDD-HHMMSS.csv instead.
// Each line is published too, for the archiver and the house console: <TOPIC>, retained (a subscriber has the latest at once),
// {"ts":<unix time>,"<register>":<value or null>,...,"alarms":["<description>",...],"alarmClasses":"C"}: with the alarms on (every
// alarm register the model has, as thermia-status reads them: the classes by letter, the rest by description, less a trailing
// " alarm"); null where they couldn't be read. The alarms are in the message only, not the CSV. ALARMS_IGNORE: those named there
// (false ones: a sensor that isn't fitted) are left out of "alarms" - in "alarmsIgnored" instead, while they're on - and, when
// they're the only ones on, the classes too (they're on for them alone). The Thermia doesn't say which class an alarm is in, so
// with another on as well the classes are as read.
//
// With them, the hot water as named here: "hotWaterLevel" (off, economy, normal, comfort - as the settings match a level - or custom, or
// boost), "hotWaterBoost" (true while one runs), "hotWaterBoostUntil" (its time limit, unix time, or null).
//
// And requests (the house's huustool protocol, as the other bridges'): <REQUEST_PREFIX>/request -> <REQUEST_PREFIX>/response, served
// between the lines on the loop's own thread, each on a connection of its own. Two levels, as the ventilation's bridge has them:
//   named      hot-water {"level":"off|economy|normal|comfort"} - off: tap water disabled; a level: its start and stop temperatures
//              (HOT_WATER_<LEVEL>="start stop"), then tap water enabled. hot-water-boost {"on":true,"minutes":180}: a charge to the
//              boost's temperatures now (HOT_WATER_BOOST), then the settings it had put back - when the tank's weighted temperature is
//              within a degree of the boost's stop, or after the minutes (or {"on":false}); kept in STATE_FILE over a restart. A level
//              set while a boost runs ends it (not put back).
//   registers  modbus-read {"register":"…"} or {"registers":["…",…]} (any, scaled as the line has them); modbus-write
//              {"register":"…","value":…} - an enable* coil (0 or 1) or a set* holding register (as the line has it: 55.0), written
//              and read back. For what the named ones don't cover: prefer those.
//   and refresh (a line now), ping, describe. Each write is logged, and the line read and published at once after it.
// REQUESTS=all (read: the writes refused; none: no requests); WRITES=dry logs each write, and makes none (to try requests out).
//
// Settings by environment (systemd: /etc/default/thermia-mqtt), the defaults:
//   THERMIA_ADDRESS=192.168.0.106 THERMIA_MODEL=mega INTERVAL=30 DIRECTORY=/var/log/thermia (DIRECTORY=none: published only)
//   BROKER=localhost BROKER_PORT=1883 TOPIC=thermia/values (BROKER=none: the files only)
//   REGISTERS= (register names, separated by spaces or commas: in place of the list below)
//   ALARMS_IGNORE= (alarm register names, alarm*, separated by spaces or commas: alarmHeatingTemperatureRoomSensor)
//   REQUEST_PREFIX=thermia REQUESTS=all WRITES=real STATE_FILE=/var/lib/thermia-mqtt/state
//   HOT_WATER_ECONOMY="38 48" HOT_WATER_NORMAL="40 54" HOT_WATER_COMFORT="42 60" HOT_WATER_BOOST="55 62" HOT_WATER_BOOST_MINUTES=180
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

#include <math.h>

#include "common_thermia.h"

// the house's huustool request helper (as the other bridges'), over this file's own libmosquitto client
static struct mosquitto *g_mosq = NULL;
static bool mqtt_subscribe(const char *topic) {
    (void)topic; // subscribed in on_connect (and again on each reconnect)
    return true;
}
static void mqtt_send_with(const char *topic, const char *message, const int length, const int qos, const bool retain) {
    if (g_mosq != NULL)
        mosquitto_publish(g_mosq, NULL, topic, length, message, qos, retain);
}
#include "include/request_linux.h"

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
    const char *thermia_address, *directory, *broker, *topic, *request_prefix, *state_file;
    model_t thermia_model;
    int interval, broker_port, boost_minutes;
    request_policy_t requests;
    bool dry; // WRITES=dry: each write logged, none made
} g_cfg;

// the hot water's levels: off (tap water disabled), then each a start and stop temperature; and the boost's
#define LEVEL_OFF 0
#define LEVEL_COUNT 4
static const char *const LEVEL_NAMES[LEVEL_COUNT] = { "off", "economy", "normal", "comfort" };
static const char *const LEVEL_SETTINGS[LEVEL_COUNT] = { NULL, "HOT_WATER_ECONOMY", "HOT_WATER_NORMAL", "HOT_WATER_COMFORT" };
static const char *const LEVEL_DEFAULTS[LEVEL_COUNT] = { NULL, "38 48", "40 54", "42 60" };
typedef struct {
    double start, stop;
} temperatures_t;
static temperatures_t g_levels[LEVEL_COUNT], g_boost_to;
#define TEMPERATURE_LOWEST  20.0
#define TEMPERATURE_HIGHEST 65.0
#define BOOST_REACHED       1.0 // the boost done: the tank's weighted temperature within this of its stop

// the hot water as read: its settings (enabled, start, stop) and the tank's weighted temperature
typedef struct {
    bool ok, enabled;
    double start, stop, weighted;
} hot_water_t;
static hot_water_t g_hot_water;
static bool read_hot_water(hot_water_t *hw);

// a boost running: until when, and the settings to put back (kept in STATE_FILE)
static struct {
    bool active;
    time_t until;
    bool enabled;
    double start, stop;
} g_boost;
static volatile bool g_publish_now = false; // a write made: a line read and published at once

static const char *g_registers[REGISTERS_MAXIMUM];
static char g_values[REGISTERS_MAXIMUM][32]; // the latest: each register's value as text, empty where its read failed
static int g_register_count = 0;
static char *g_header = NULL; // once the registers are checked, at the first connection
static char g_day[16] = "", g_path[512] = "";
static char g_alarms[4096] = "", g_alarm_classes[16] = ""; // the alarms on: a JSON array's items, and the classes' letters
static char g_alarms_ignored[1024] = "";                    // ... and those on that ALARMS_IGNORE names: a JSON array's items
#define ALARMS_IGNORE_MAXIMUM 16
static const char *g_alarms_ignore[ALARMS_IGNORE_MAXIMUM]; // ALARMS_IGNORE's register names
static int g_alarms_ignore_count = 0;
static bool g_alarms_ok = false;
static volatile sig_atomic_t g_stop = 0;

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
    g_cfg.request_prefix = env_string("REQUEST_PREFIX", "thermia");
    g_cfg.state_file = env_string("STATE_FILE", "/var/lib/thermia-mqtt/state");
    g_cfg.dry = strcmp(env_string("WRITES", "real"), "dry") == 0;
    if (!request_policy_parse(env_string("REQUESTS", "all"), &g_cfg.requests)) {
        fprintf(stderr, "REQUESTS: all, read or none\n");
        exit(1);
    }
    for (int i = 1; i <= LEVEL_COUNT; i++) {
        const bool boost = i == LEVEL_COUNT;
        const char *name = boost ? "HOT_WATER_BOOST" : LEVEL_SETTINGS[i];
        const char *text = env_string(name, boost ? "55 62" : LEVEL_DEFAULTS[i]);
        temperatures_t *t = boost ? &g_boost_to : &g_levels[i];
        if (sscanf(text, "%lf %lf", &t->start, &t->stop) != 2 || t->start >= t->stop || t->start < TEMPERATURE_LOWEST || t->stop > TEMPERATURE_HIGHEST) {
            fprintf(stderr, "%s: \"start stop\", start below stop, within %.0f..%.0f (not '%s')\n", name, TEMPERATURE_LOWEST, TEMPERATURE_HIGHEST, text);
            exit(1);
        }
    }
    g_cfg.boost_minutes = atoi(env_string("HOT_WATER_BOOST_MINUTES", "180"));
    if (g_cfg.boost_minutes < 10 || g_cfg.boost_minutes > 360) {
        fprintf(stderr, "HOT_WATER_BOOST_MINUTES: 10..360\n");
        exit(1);
    }

    const char *ignore = getenv("ALARMS_IGNORE");
    if (ignore != NULL && *ignore != '\0') {
        char *copy = strdup(ignore); // kept: the names point into it
        for (char *name = strtok(copy, " ,\t\n"); name != NULL; name = strtok(NULL, " ,\t\n")) {
            bool known = false;
            for (int i = 0; i < thermia_register_count() && !known; i++)
                known = strcmp(thermia_register_name(i), name) == 0;
            if (!known || strncmp(name, "alarm", 5) != 0 || strcmp(name, "alarmHeatpumpSum") == 0 || strncmp(name, "alarmHeatpumpClass", 18) == 0) {
                fprintf(stderr, "ALARMS_IGNORE: %s: not an alarm register (common_thermia_registers.txt: alarm*, not the sum or a class)\n", name);
                exit(1);
            }
            if (g_alarms_ignore_count == ALARMS_IGNORE_MAXIMUM) {
                fprintf(stderr, "ALARMS_IGNORE: %d at most\n", ALARMS_IGNORE_MAXIMUM);
                exit(1);
            }
            g_alarms_ignore[g_alarms_ignore_count++] = name;
        }
    }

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

static bool alarm_ignored(const char *name) {
    for (int i = 0; i < g_alarms_ignore_count; i++)
        if (strcmp(g_alarms_ignore[i], name) == 0)
            return true;
    return false;
}

// every alarm the model has, those on, as thermia-status reads them: the classes by letter (alarmHeatpumpClassA..), the rest by
// description less a trailing " alarm" (ALARMS_IGNORE's apart; the classes left out if they're the only ones); false if a read failed
static bool read_alarms(void) {
    g_alarms[0] = '\0';
    g_alarm_classes[0] = '\0';
    g_alarms_ignored[0] = '\0';
    int shown = 0, ignored = 0;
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
        const bool ignore = alarm_ignored(name);
        char *into = ignore ? g_alarms_ignored : g_alarms;
        const size_t into_size = ignore ? sizeof(g_alarms_ignored) : sizeof(g_alarms), used = strlen(into);
        snprintf(into + used, into_size - used, "%s%s", used ? "," : "", quoted);
        if (ignore)
            ignored++;
        else
            shown++;
    }
    if (ignored > 0 && shown == 0)
        g_alarm_classes[0] = '\0';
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
    if (failures < FAILURES_MAXIMUM)
        read_hot_water(&g_hot_water);
    else
        g_hot_water.ok = false;
    thermia_modbus_close();
    return failures < FAILURES_MAXIMUM;
}

// ------------------------------------------------------------------------------------------------------------------------
// the hot water: its settings read and named, a level set, a boost run (on the connection open)

static bool read_scaled(const char *name, double *value) {
    int raw;
    if (!thermia_modbus_read_register_int(name, &raw))
        return false;
    const int scale = thermia_register_scale(name);
    *value = scale > 1 ? (double)raw / scale : (double)raw;
    return true;
}

static bool read_hot_water(hot_water_t *hw) {
    hw->ok = thermia_modbus_read_register_bit("enableHeatpumpTapWater", &hw->enabled) && read_scaled("setTapwaterStartTemperature", &hw->start) &&
             read_scaled("setTapwaterStopTemperature", &hw->stop) && read_scaled("valueTapwaterWeightedTemperature", &hw->weighted);
    return hw->ok;
}

static bool same(double a, double b) { return fabs(a - b) < 0.05; }

// the settings' name: off, a level, boost (a boost's own), or custom
static const char *level_name(bool enabled, double start, double stop) {
    if (!enabled)
        return "off";
    for (int i = 1; i < LEVEL_COUNT; i++)
        if (same(start, g_levels[i].start) && same(stop, g_levels[i].stop))
            return LEVEL_NAMES[i];
    if (same(start, g_boost_to.start) && same(stop, g_boost_to.stop))
        return "boost";
    return "custom";
}

// a write: an enable* coil or a set* holding register, by name, its value as the line has it (scaled); read back (WRITES=dry: logged)
static bool write_setting(const char *name, double value, char *error, size_t error_size) {
    const bool bit = strncmp(name, "enable", 6) == 0;
    if (!bit && strncmp(name, "set", 3) != 0) {
        snprintf(error, error_size, "%s: not a setting (an enable* coil or a set* holding register)", name);
        return false;
    }
    if (!thermia_register_supported(name)) {
        snprintf(error, error_size, "%s: not known, or not supported by the model", name);
        return false;
    }
    const int scale = thermia_register_scale(name);
    const long raw = bit ? (value != 0.0) : lround(value * (scale > 1 ? scale : 1));
    if (bit ? (value != 0.0 && value != 1.0) : (raw < -32768 || raw > 65535)) {
        snprintf(error, error_size, "%s: %g: out of range", name, value);
        return false;
    }
    if (g_cfg.dry) {
        log_line("write (dry, not made): %s = %g (raw %ld)", name, value, raw);
        return true;
    }
    if (!(bit ? thermia_modbus_write_register_bit(name, raw != 0) : thermia_modbus_write_register_int(name, (int)raw))) {
        snprintf(error, error_size, "%s: the write failed", name);
        return false;
    }
    bool back_bit = false;
    int back = 0;
    if (!(bit ? thermia_modbus_read_register_bit(name, &back_bit) : thermia_modbus_read_register_int(name, &back))) {
        snprintf(error, error_size, "%s: written, but not read back", name);
        return false;
    }
    if (bit ? (back_bit != (raw != 0)) : (back != (int)raw)) {
        snprintf(error, error_size, "%s: written %ld, read back %d", name, raw, bit ? (int)back_bit : back);
        return false;
    }
    log_line("write: %s = %g (raw %ld), read back", name, value, raw);
    return true;
}

// the settings: start and stop first (so it doesn't charge towards the old), then enabled; off: only disabled
static bool write_hot_water(bool enabled, double start, double stop, char *error, size_t error_size) {
    if (enabled && !(write_setting("setTapwaterStartTemperature", start, error, error_size) && write_setting("setTapwaterStopTemperature", stop, error, error_size)))
        return false;
    return write_setting("enableHeatpumpTapWater", enabled ? 1 : 0, error, error_size);
}

// the settings a boost found put back, exactly: disabled first (so it stops charging), then the temperatures; enabled, as a level is
static bool restore_hot_water(char *error, size_t error_size) {
    if (g_boost.enabled)
        return write_hot_water(true, g_boost.start, g_boost.stop, error, error_size);
    return write_setting("enableHeatpumpTapWater", 0, error, error_size) && write_setting("setTapwaterStartTemperature", g_boost.start, error, error_size) &&
           write_setting("setTapwaterStopTemperature", g_boost.stop, error, error_size);
}

static void boost_save(void) {
    if (!g_boost.active) {
        if (unlink(g_cfg.state_file) != 0 && errno != ENOENT)
            log_line("%s: %s", g_cfg.state_file, strerror(errno));
        return;
    }
    char directory[512];
    snprintf(directory, sizeof(directory), "%s", g_cfg.state_file);
    char *slash = strrchr(directory, '/');
    if (slash != NULL && slash != directory) {
        *slash = '\0';
        mkdir(directory, 0755);
    }
    FILE *f = fopen(g_cfg.state_file, "w");
    if (f == NULL || fprintf(f, "boost %lld %d %.2f %.2f\n", (long long)g_boost.until, g_boost.enabled ? 1 : 0, g_boost.start, g_boost.stop) < 0 || fclose(f) != 0)
        log_line("%s: can't keep the boost: %s", g_cfg.state_file, strerror(errno));
}

static void boost_load(void) {
    FILE *f = fopen(g_cfg.state_file, "r");
    if (f == NULL)
        return;
    long long until;
    int enabled;
    if (fscanf(f, "boost %lld %d %lf %lf", &until, &enabled, &g_boost.start, &g_boost.stop) == 4) {
        g_boost.active = true, g_boost.until = (time_t)until, g_boost.enabled = enabled != 0;
        log_line("a boost running (from before): until %lld, then back to %s", until, level_name(g_boost.enabled, g_boost.start, g_boost.stop));
    }
    fclose(f);
}

// after a line: a boost done (the tank there, or its time up) has its settings put back
static void boost_check(const time_t now) {
    if (!g_boost.active || !g_hot_water.ok)
        return;
    const bool reached = g_hot_water.weighted >= g_boost_to.stop - BOOST_REACHED, late = now >= g_boost.until;
    if (!reached && !late)
        return;
    if (!thermia_modbus_open(g_cfg.thermia_address, 502, g_cfg.thermia_model))
        return; // again after the next line
    char error[256] = "";
    if (restore_hot_water(error, sizeof(error))) {
        log_line("boost: done (%s, the tank at %.1f): back to %s", reached ? "reached" : "its time up", g_hot_water.weighted, level_name(g_boost.enabled, g_boost.start, g_boost.stop));
        g_boost.active = false;
        boost_save();
        g_publish_now = true;
    } else
        log_line("boost: done, but not put back: %s (again after the next line)", error);
    thermia_modbus_close();
}

// ------------------------------------------------------------------------------------------------------------------------
// requests

static const request_op_t REQUEST_OPS[] = {
    { "refresh", "", "read the Thermia now, and publish the line", false },
    { "hot-water", "level (off, economy, normal, comfort)",
      "set the hot water: off (tap water disabled), or a level's start and stop temperatures and tap water enabled; read back, the line published", true },
    { "hot-water-boost", "on (true, false); minutes (10..360: HOT_WATER_BOOST_MINUTES if not given)",
      "a charge to the boost's temperatures now, then the settings it had put back (the tank there, or the minutes up); false: put back now", true },
    { "modbus-read", "register | registers [..]", "registers by name (common_thermia_registers.txt), scaled as the line has them", false },
    { "modbus-write", "register, value", "an enable* coil (0, 1) or a set* holding register (scaled as the line has it: 55.0), written and read back", true },
};

static void request_ping_thermia(cJSON *result) {
    cJSON_AddStringToObject(result, "thermia", g_cfg.thermia_address);
    cJSON_AddBoolToObject(result, "dry", g_cfg.dry);
}

static void hot_water_result(cJSON *result) {
    if (!read_hot_water(&g_hot_water))
        return;
    cJSON_AddStringToObject(result, "level", level_name(g_hot_water.enabled, g_hot_water.start, g_hot_water.stop));
    cJSON_AddBoolToObject(result, "enabled", g_hot_water.enabled);
    cJSON_AddNumberToObject(result, "start", g_hot_water.start);
    cJSON_AddNumberToObject(result, "stop", g_hot_water.stop);
    cJSON_AddNumberToObject(result, "weighted", g_hot_water.weighted);
    cJSON_AddBoolToObject(result, "boost", g_boost.active);
    if (g_boost.active)
        cJSON_AddNumberToObject(result, "boost_until", (double)g_boost.until);
}

static bool request_hot_water(const cJSON *request, cJSON *result, char *error, size_t error_size) {
    const cJSON *level = cJSON_GetObjectItemCaseSensitive(request, "level");
    int index = -1;
    for (int i = 0; cJSON_IsString(level) && i < LEVEL_COUNT; i++)
        if (strcmp(level->valuestring, LEVEL_NAMES[i]) == 0)
            index = i;
    if (index < 0) {
        snprintf(error, error_size, "level: off, economy, normal or comfort");
        return false;
    }
    if (!write_hot_water(index != LEVEL_OFF, g_levels[index].start, g_levels[index].stop, error, error_size))
        return false;
    if (g_boost.active) {
        log_line("boost: ended by the level set (%s): not put back", LEVEL_NAMES[index]);
        g_boost.active = false;
        boost_save();
    }
    log_line("hot water: %s%s", LEVEL_NAMES[index], g_cfg.dry ? " (dry)" : "");
    hot_water_result(result);
    return true;
}

static bool request_boost(const cJSON *request, cJSON *result, char *error, size_t error_size) {
    const cJSON *on = cJSON_GetObjectItemCaseSensitive(request, "on");
    if (!cJSON_IsBool(on)) {
        snprintf(error, error_size, "on: true or false");
        return false;
    }
    int minutes = g_cfg.boost_minutes;
    if (cJSON_GetObjectItemCaseSensitive(request, "minutes") != NULL && !request_integer(request, "minutes", 10, 360, &minutes, error, error_size))
        return false;
    if (cJSON_IsFalse(on)) {
        if (g_boost.active) {
            if (!restore_hot_water(error, error_size))
                return false;
            log_line("boost: stopped: back to %s", level_name(g_boost.enabled, g_boost.start, g_boost.stop));
            g_boost.active = false;
            boost_save();
        }
        hot_water_result(result);
        return true;
    }
    if (!g_boost.active) {
        hot_water_t now;
        if (!read_hot_water(&now)) {
            snprintf(error, error_size, "the hot water's settings: not read");
            return false;
        }
        if (!write_hot_water(true, g_boost_to.start, g_boost_to.stop, error, error_size))
            return false;
        g_boost.enabled = now.enabled, g_boost.start = now.start, g_boost.stop = now.stop;
    }
    g_boost.active = true;
    g_boost.until = time(NULL) + (time_t)minutes * 60;
    boost_save();
    log_line("boost: to %.1f for %d min at most, then back to %s%s", g_boost_to.stop, minutes, level_name(g_boost.enabled, g_boost.start, g_boost.stop), g_cfg.dry ? " (dry)" : "");
    hot_water_result(result);
    return true;
}

static bool request_read(const cJSON *request, cJSON *result, char *error, size_t error_size) {
    const cJSON *one = cJSON_GetObjectItemCaseSensitive(request, "register"), *many = cJSON_GetObjectItemCaseSensitive(request, "registers");
    if (!cJSON_IsString(one) && !cJSON_IsArray(many)) {
        snprintf(error, error_size, "register (a name) or registers (names)");
        return false;
    }
    cJSON *values = cJSON_AddObjectToObject(result, "values");
    const cJSON *item = cJSON_IsString(one) ? one : many->child;
    for (int n = 0; item != NULL && n < 64; item = cJSON_IsString(one) ? NULL : item->next, n++) {
        if (!cJSON_IsString(item) || !thermia_register_supported(item->valuestring)) {
            snprintf(error, error_size, "%s: not known, or not supported by the model", cJSON_IsString(item) ? item->valuestring : "(not a name)");
            return false;
        }
        char text[32];
        bool ok;
        read_value(item->valuestring, text, sizeof(text), &ok);
        if (ok)
            cJSON_AddNumberToObject(values, item->valuestring, atof(text));
        else
            cJSON_AddNullToObject(values, item->valuestring);
    }
    return true;
}

static bool request_write(const cJSON *request, cJSON *result, char *error, size_t error_size) {
    const cJSON *name = cJSON_GetObjectItemCaseSensitive(request, "register"), *value = cJSON_GetObjectItemCaseSensitive(request, "value");
    if (!cJSON_IsString(name) || !cJSON_IsNumber(value)) {
        snprintf(error, error_size, "register (a name) and value (a number)");
        return false;
    }
    if (!write_setting(name->valuestring, value->valuedouble, error, error_size))
        return false;
    char text[32];
    bool ok;
    read_value(name->valuestring, text, sizeof(text), &ok);
    cJSON_AddStringToObject(result, "register", name->valuestring);
    if (ok)
        cJSON_AddNumberToObject(result, "value", atof(text));
    cJSON_AddBoolToObject(result, "dry", g_cfg.dry);
    return true;
}

// a request, on a connection of its own (the line's is closed between lines)
static bool request_handle(const char *op, const cJSON *request, cJSON *result, char *error, size_t error_size) {
    if (strcmp(op, "refresh") == 0) {
        g_publish_now = true;
        cJSON_AddStringToObject(result, "refresh", "a line read and published now");
        return true;
    }
    if (!thermia_modbus_open(g_cfg.thermia_address, 502, g_cfg.thermia_model)) {
        snprintf(error, error_size, "the Thermia (%s): not reached", g_cfg.thermia_address);
        return false;
    }
    if (g_header == NULL)
        settle_registers();
    bool ok = false;
    if (strcmp(op, "hot-water") == 0)
        ok = request_hot_water(request, result, error, error_size);
    else if (strcmp(op, "hot-water-boost") == 0)
        ok = request_boost(request, result, error, error_size);
    else if (strcmp(op, "modbus-read") == 0)
        ok = request_read(request, result, error, error_size);
    else if (strcmp(op, "modbus-write") == 0)
        ok = request_write(request, result, error, error_size);
    else
        snprintf(error, error_size, "no op '%s'", op);
    thermia_modbus_close();
    if (ok && strcmp(op, "modbus-read") != 0)
        g_publish_now = true;
    return ok;
}

// ------------------------------------------------------------------------------------------------------------------------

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
    if (used < size && g_hot_water.ok)
        used += (size_t)snprintf(json + used, size - used, ",\"hotWaterLevel\":\"%s\"", g_boost.active ? "boost" : level_name(g_hot_water.enabled, g_hot_water.start, g_hot_water.stop));
    if (used < size) {
        if (g_boost.active)
            used += (size_t)snprintf(json + used, size - used, ",\"hotWaterBoost\":true,\"hotWaterBoostUntil\":%lld", (long long)g_boost.until);
        else
            used += (size_t)snprintf(json + used, size - used, ",\"hotWaterBoost\":false,\"hotWaterBoostUntil\":null");
    }
    if (used < size) {
        if (g_alarms_ok)
            used += (size_t)snprintf(json + used, size - used, ",\"alarms\":[%s]", g_alarms);
        else
            used += (size_t)snprintf(json + used, size - used, ",\"alarms\":null");
        if (used < size && g_alarms_ignore_count > 0) {
            if (g_alarms_ok)
                used += (size_t)snprintf(json + used, size - used, ",\"alarmsIgnored\":[%s]", g_alarms_ignored);
            else
                used += (size_t)snprintf(json + used, size - used, ",\"alarmsIgnored\":null");
        }
        if (used < size) {
            if (g_alarms_ok)
                used += (size_t)snprintf(json + used, size - used, ",\"alarmClasses\":\"%s\"}", g_alarm_classes);
            else
                used += (size_t)snprintf(json + used, size - used, ",\"alarmClasses\":null}");
        }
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
    if (rc == 0) {
        log_line("mqtt: connected to %s:%d, publishing %s", g_cfg.broker, g_cfg.broker_port, g_cfg.topic);
        if (g_cfg.requests != REQUESTS_NONE)
            mosquitto_subscribe(mosq, NULL, request_state.topic_request, 1);
    } else
        log_line("mqtt: connection refused: %s", mosquitto_connack_string(rc));
}

static void on_disconnect(struct mosquitto *mosq, void *userdata, int rc) {
    (void)mosq;
    (void)userdata;
    if (rc != 0 && !g_stop)
        log_line("mqtt: connection to %s:%d lost, reconnecting", g_cfg.broker, g_cfg.broker_port);
}

static void on_message(struct mosquitto *mosq, void *userdata, const struct mosquitto_message *message) {
    (void)mosq;
    (void)userdata;
    request_receive(message->topic, (const char *)message->payload, message->payloadlen);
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
    mosquitto_message_callback_set(g_mosq, on_message);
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

    log_line("thermia-mqtt: the Thermia %s (%s), %d registers every %ds, to %s%s and %s", g_cfg.thermia_address,
             g_cfg.thermia_model == MODEL_INVERTER ? "inverter" : "mega", g_register_count, g_cfg.interval, files ? g_cfg.directory : "no files",
             files ? "/thermia-YYYYMMDD.csv" : "", strcmp(g_cfg.broker, "none") == 0 ? "no broker" : g_cfg.topic);
    for (int i = 0; i < g_alarms_ignore_count; i++)
        log_line("alarm ignored: %s (%s)", g_alarms_ignore[i], thermia_register_description(g_alarms_ignore[i]));
    boost_load();
    if (strcmp(g_cfg.broker, "none") != 0)
        request_begin("thermia-mqtt", g_cfg.request_prefix, REQUEST_OPS, (int)(sizeof(REQUEST_OPS) / sizeof(REQUEST_OPS[0])), g_cfg.requests, false);
    log_line("hot water: economy %.0f-%.0f, normal %.0f-%.0f, comfort %.0f-%.0f, boost %.0f-%.0f (%d min at most)%s", g_levels[1].start, g_levels[1].stop, g_levels[2].start,
             g_levels[2].stop, g_levels[3].start, g_levels[3].stop, g_boost_to.start, g_boost_to.stop, g_cfg.boost_minutes, g_cfg.dry ? "; WRITES=dry: none made" : "");
    mqtt_start();

    static char line[16384], json[16384];
    time_t lost_at = 0; // when the Thermia stopped answering (0: it answers)
    while (!g_stop) {
        const time_t now = time(NULL);
        time_t next = (now / g_cfg.interval + 1) * g_cfg.interval;
        while (!g_stop && time(NULL) < next && !g_publish_now) { // the requests between the lines
            request_poll(request_handle, request_ping_thermia);
            usleep(200 * 1000);
        }
        if (g_stop)
            break;
        if (g_publish_now) { // after a write: a line now (published; the CSV keeps to its interval)
            g_publish_now = false;
            if (sample() && format_json(json, sizeof(json), time(NULL)))
                mqtt_publish(json);
            boost_check(time(NULL));
            continue;
        }
        if (sample()) {
            if (lost_at != 0)
                log_line("the Thermia answers again, after %lds", (long)(next - lost_at));
            lost_at = 0;
            if (files && format_line(line, sizeof(line), next))
                write_line(line, next);
            if (format_json(json, sizeof(json), next))
                mqtt_publish(json);
            boost_check(next);
        } else if (lost_at == 0) {
            lost_at = next;
            log_line("the Thermia can't be read - lines dropped until it can");
        }
    }
    log_line("stopping");
    mqtt_stop();
    return 0;
}
