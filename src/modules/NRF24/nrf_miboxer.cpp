#include "nrf_miboxer.h"
#include "core/display.h"
#include "core/mykeyboard.h"
#include "core/sd_functions.h"
#include "nrf_common.h"
#include <ArduinoJson.h>
#include <globals.h>

namespace {

// MiLight remotes use a PL1167/LT8900 radio. The nRF24 can talk to it when the PL1167 preamble,
// syncword and trailer are folded into a 5-byte address and every byte is sent bit-reversed.
struct MiBoxerRadioConfig {
    const char *name;
    uint16_t syncword0;
    uint16_t syncword3;
    uint8_t packetLength;
    uint8_t channels[3];
    uint8_t preamble;
    uint8_t trailer;
};

const MiBoxerRadioConfig RADIO_CONFIGS[] = {
    {"RGBW",    0x147A, 0x258B, 7, {9, 40, 71}, 0xAA, 0x05},
    {"CCT",     0x050A, 0x55AA, 7, {4, 39, 74}, 0xAA, 0x05},
    {"RGB+CCT", 0x7236, 0x1809, 9, {8, 39, 70}, 0xAA, 0x05},
    {"RGB",     0x9AAB, 0xBCCD, 6, {3, 38, 73}, 0x55, 0x0A},
    {"FUT020",  0x50A0, 0xAA55, 6, {6, 41, 76}, 0xAA, 0x0A},
};
constexpr uint8_t NUM_CONFIGS = sizeof(RADIO_CONFIGS) / sizeof(RADIO_CONFIGS[0]);
constexpr uint8_t V2_CONFIG = 2;
constexpr uint8_t V2_LEN = 9;
constexpr uint8_t MAX_FRAME = 9;
constexpr uint8_t SYNCWORD_LENGTH = 5;
constexpr int SEND_REPEATS = 50;
constexpr uint32_t LISTEN_SLICE_MS = 40;

constexpr uint8_t V2_PROTO_RGB_CCT = 0x20;
constexpr uint8_t V2_PROTO_FUT089 = 0x25;
constexpr uint8_t V2_CMD_ON_OFF = 0x01;
constexpr uint8_t V2_OFFSET_JUMP_START = 0x54;

const char *CAPTURE_DIR = "/BruceNRF";
const char *CAPTURE_FILE = "/BruceNRF/miboxer.mbx";
const char *LEGACY_CAPTURE_FILE = "/BruceNRF/miboxer.json";

const uint8_t V2_OFFSETS[8][4] = {
    {0x45, 0x1F, 0x14, 0x5C}, // request type
    {0x2B, 0xC9, 0xE3, 0x11}, // id 1
    {0x6D, 0x5F, 0x8A, 0x2B}, // id 2
    {0xAF, 0x03, 0x1D, 0xF3}, // command
    {0x1A, 0xE2, 0xF0, 0xD1}, // argument
    {0x04, 0xD8, 0x71, 0x42}, // sequence
    {0xAF, 0x04, 0xDD, 0x07}, // group
    {0x61, 0x13, 0x38, 0x64}  // checksum
};

struct Capture {
    bool valid = false;
    uint8_t config = 0;
    uint8_t frameLen = 0;
    uint8_t frame[MAX_FRAME] = {0};
};

struct V2Info {
    uint8_t proto;
    uint16_t id;
    uint8_t command;
    uint8_t arg;
    uint8_t sequence;
    uint8_t group;
    bool held;
};

uint8_t syncword[SYNCWORD_LENGTH];
uint8_t payloadSize = 0;
uint8_t sequence = 0;
bool sequenceSeeded = false;
String lastError;

uint8_t reverseBits(uint8_t b) {
    b = (b & 0xF0) >> 4 | (b & 0x0F) << 4;
    b = (b & 0xCC) >> 2 | (b & 0x33) << 2;
    b = (b & 0xAA) >> 1 | (b & 0x55) << 1;
    return b;
}

uint16_t calcCrc(const uint8_t *data, size_t len) {
    uint16_t state = 0;
    for (size_t i = 0; i < len; i++) {
        uint8_t byte = data[i];
        for (int j = 0; j < 8; j++) {
            if ((byte ^ state) & 0x01) state = (state >> 1) ^ 0x8408;
            else state >>= 1;
            byte >>= 1;
        }
    }
    return state;
}

uint8_t v2Offset(uint8_t index, uint8_t key, uint8_t jumpStart) {
    uint8_t offset = V2_OFFSETS[index - 1][key % 4];
    if (jumpStart > 0 && key >= jumpStart && key < jumpStart + 0x80) offset += 0x80;
    return offset;
}

uint8_t v2XorKey(uint8_t key) {
    const uint8_t shift = (key & 0x0F) < 0x04 ? 0 : 1;
    const uint8_t x = (((key & 0xF0) >> 4) + shift + 6) % 8;
    const uint8_t msn = (((4 + x) ^ 1) & 0x0F) << 4;
    const uint8_t lsn = ((((key & 0x0F) + 4) ^ 2) & 0x0F);
    return msn | lsn;
}

void v2Decode(uint8_t *packet) {
    const uint8_t key = v2XorKey(packet[0]);
    for (uint8_t i = 1; i <= 8; i++) {
        packet[i] = (uint8_t)(packet[i] - v2Offset(i, packet[0], V2_OFFSET_JUMP_START)) ^ key;
    }
}

void v2Encode(uint8_t *packet) {
    const uint8_t key = v2XorKey(packet[0]);
    uint8_t sum = key;
    for (uint8_t i = 1; i <= 7; i++) {
        sum += packet[i];
        packet[i] = (uint8_t)(packet[i] ^ key) + v2Offset(i, packet[0], V2_OFFSET_JUMP_START);
    }
    packet[8] = (uint8_t)((uint8_t)(sum + 2) ^ key) + v2Offset(8, packet[0], 0);
}

uint8_t nextSequence() {
    if (!sequenceSeeded) {
        sequence = (uint8_t)esp_random();
        sequenceSeeded = true;
    }
    return sequence++;
}

String toHex(const uint8_t *data, size_t len) {
    String out;
    char buf[3];
    for (size_t i = 0; i < len; i++) {
        snprintf(buf, sizeof(buf), "%02X", data[i]);
        out += buf;
    }
    return out;
}

bool fromHex(const String &hex, uint8_t *out, uint8_t &len, uint8_t maxLen) {
    if (hex.length() % 2 != 0 || hex.length() / 2 > maxLen) return false;
    len = hex.length() / 2;
    for (uint8_t i = 0; i < len; i++) out[i] = (uint8_t)strtol(hex.substring(i * 2, i * 2 + 2).c_str(), NULL, 16);
    return true;
}

uint8_t numGroups(uint8_t proto) { return proto == V2_PROTO_FUT089 ? 8 : 4; }

bool decodeInfo(const Capture &cap, V2Info &info) {
    if (cap.config != V2_CONFIG || cap.frameLen != V2_LEN) return false;
    uint8_t d[V2_LEN];
    memcpy(d, cap.frame, V2_LEN);
    v2Decode(d);
    info = {d[1], (uint16_t)(d[2] << 8 | d[3]), (uint8_t)(d[4] & 0x7F), d[5], d[6], d[7], (d[4] & 0x80) != 0};
    return info.proto == V2_PROTO_RGB_CCT || info.proto == V2_PROTO_FUT089;
}

// The group byte is not reliable on these remotes, the on/off argument carries the zone instead.
int zoneOf(const V2Info &info) {
    const uint8_t n = numGroups(info.proto);
    if (info.command == V2_CMD_ON_OFF && !info.held) {
        if (info.arg <= n) return info.arg;
        if (info.arg <= 2 * n + 1) return info.arg - (n + 1);
    }
    return info.group;
}

String actionOf(const V2Info &info) {
    const uint8_t n = numGroups(info.proto);
    if (info.command == V2_CMD_ON_OFF && !info.held) {
        if (info.arg <= n) return info.arg == 0 ? "ON (toutes zones)" : "ON zone " + String(info.arg);
        if (info.arg <= 2 * n + 1) {
            const int zone = info.arg - (n + 1);
            return zone == 0 ? "OFF (toutes zones)" : "OFF zone " + String(zone);
        }
    }
    char buf[24];
    snprintf(buf, sizeof(buf), "cmd %02X arg %02X", info.command | (info.held ? 0x80 : 0), info.arg);
    return buf;
}

String describe(const Capture &cap) {
    V2Info info;
    if (decodeInfo(cap, info)) {
        char id[8];
        snprintf(id, sizeof(id), "%04X", info.id);
        return String(info.proto == V2_PROTO_FUT089 ? "FUT089" : "RGB+CCT") + " id " + id + " zone " +
               String(zoneOf(info)) + " | " + actionOf(info);
    }
    return String(RADIO_CONFIGS[cap.config].name) + " trame " + toHex(cap.frame, cap.frameLen);
}

bool saveCapture(const Capture &cap) {
    FS *fs;
    if (!getFsStorage(fs)) return false;
    if (!fs->exists(CAPTURE_DIR)) fs->mkdir(CAPTURE_DIR);
    File file = fs->open(CAPTURE_FILE, FILE_WRITE);
    if (!file) return false;

    JsonDocument doc;
    doc["type"] = RADIO_CONFIGS[cap.config].name;
    doc["config"] = cap.config;
    doc["frame"] = toHex(cap.frame, cap.frameLen);
    V2Info info;
    if (decodeInfo(cap, info)) {
        char id[8];
        snprintf(id, sizeof(id), "%04X", info.id);
        doc["protocol"] = info.proto;
        doc["id"] = id;
        doc["zone"] = zoneOf(info);
        doc["action"] = actionOf(info);
    }
    serializeJsonPretty(doc, file);
    file.close();
    return true;
}

bool loadCaptureFrom(const String &path, Capture &cap) {
    cap.valid = false;
    FS *fs;
    if (!getFsStorage(fs) || !fs->exists(path)) return false;
    File file = fs->open(path, FILE_READ);
    if (!file) return false;

    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, file);
    file.close();
    if (err) return false;

    const int config = doc["config"] | -1;
    if (config < 0 || config >= NUM_CONFIGS) return false;
    cap.config = config;
    if (!fromHex(doc["frame"] | "", cap.frame, cap.frameLen, MAX_FRAME)) return false;
    if (cap.frameLen != RADIO_CONFIGS[cap.config].packetLength) return false;
    cap.valid = true;
    return true;
}

bool loadCapture(Capture &cap) {
    return loadCaptureFrom(CAPTURE_FILE, cap) || loadCaptureFrom(LEGACY_CAPTURE_FILE, cap);
}

void setupRadio(const MiBoxerRadioConfig &cfg) {
    syncword[4] = reverseBits(((cfg.syncword0 << 4) & 0xF0) | (cfg.preamble & 0x0F));
    syncword[3] = reverseBits((cfg.syncword0 >> 4) & 0xFF);
    syncword[2] = reverseBits(((cfg.syncword0 >> 12) & 0x0F) + ((cfg.syncword3 << 4) & 0xF0));
    syncword[1] = reverseBits((cfg.syncword3 >> 4) & 0xFF);
    syncword[0] = reverseBits(((cfg.syncword3 >> 12) & 0x0F) | ((cfg.trailer << 4) & 0xF0));

    // length byte + payload + 16-bit CRC
    payloadSize = cfg.packetLength + 3;

    NRFradio.stopListening();
    NRFradio.setAutoAck(false);
    NRFradio.disableDynamicPayloads();
    NRFradio.disableCRC();
    NRFradio.setDataRate(RF24_1MBPS);
    NRFradio.setPALevel(RF24_PA_MAX);
    NRFradio.setAddressWidth(SYNCWORD_LENGTH);
    NRFradio.setPayloadSize(payloadSize);
    NRFradio.openWritingPipe(syncword);
    NRFradio.openReadingPipe(1, syncword);
}

bool startRadio() {
    if (!nrf_start(NRF_MODE_SPI)) {
        lastError = "NRF24 introuvable";
        return false;
    }
    return true;
}

void stopRadio() {
    NRFradio.stopListening();
    NRFradio.powerDown();
}

bool receiveFrame(const MiBoxerRadioConfig &cfg, Capture &cap, uint8_t configIndex) {
    if (!NRFradio.available()) return false;

    uint8_t raw[MAX_FRAME + 3];
    NRFradio.read(raw, payloadSize);
    for (uint8_t i = 0; i < payloadSize; i++) raw[i] = reverseBits(raw[i]);

    const uint16_t crc = calcCrc(raw, payloadSize - 2);
    const uint16_t received = (raw[payloadSize - 1] << 8) | raw[payloadSize - 2];
    if (crc != received || raw[0] != cfg.packetLength) return false;

    cap.config = configIndex;
    cap.frameLen = raw[0];
    memcpy(cap.frame, raw + 1, cap.frameLen);
    cap.valid = true;
    return true;
}

void transmitFrame(const MiBoxerRadioConfig &cfg, const uint8_t *frame, uint8_t len) {
    uint8_t packet[MAX_FRAME + 1];
    packet[0] = len;
    memcpy(packet + 1, frame, len);
    const uint16_t crc = calcCrc(packet, len + 1);

    uint8_t out[MAX_FRAME + 3];
    for (uint8_t i = 0; i <= len; i++) out[i] = reverseBits(packet[i]);
    out[len + 1] = reverseBits(crc & 0xFF);
    out[len + 2] = reverseBits(crc >> 8);

    setupRadio(cfg);
    for (int r = 0; r < SEND_REPEATS; r++) {
        for (uint8_t ch : cfg.channels) {
            NRFradio.setChannel(2 + ch);
            NRFradio.write(out, len + 3);
        }
    }
}

void buildV2Frame(uint8_t proto, uint16_t id, uint8_t command, uint8_t arg, uint8_t group, uint8_t *frame) {
    frame[0] = 0x00;
    frame[1] = proto;
    frame[2] = id >> 8;
    frame[3] = id & 0xFF;
    frame[4] = command;
    frame[5] = arg;
    frame[6] = nextSequence();
    frame[7] = group;
    frame[8] = 0;
    v2Encode(frame);
}

void showCaptureScreen(const Capture *cap, const String &status) {
    drawMainBorderWithTitle("MiBoxer Capture");
    padprintln("");
    if (!cap) {
        padprintln("Appuie sur un bouton de");
        padprintln("ta telecommande MiBoxer");
        padprintln("(ex: ON de la lampe)");
    } else {
        V2Info info;
        if (decodeInfo(*cap, info)) {
            char id[8];
            snprintf(id, sizeof(id), "%04X", info.id);
            padprintln(String("Type : ") + (info.proto == V2_PROTO_FUT089 ? "FUT089" : "RGB+CCT"));
            padprintln(String("ID   : ") + id);
            padprintln("Zone : " + String(zoneOf(info)));
            padprintln("Cmd  : " + actionOf(info));
        } else {
            padprintln(String("Type : ") + RADIO_CONFIGS[cap->config].name);
            padprintln("Trame: " + toHex(cap->frame, cap->frameLen));
        }
        padprintln("");
        padprintln("SEL: enregistrer");
    }
    padprintln("ESC: quitter");
    if (status.length()) padprintln(status);
}

void clearStickyKeys() {
    SelPress = false;
    EscPress = false;
    AnyKeyPress = false;
    NextPress = false;
    PrevPress = false;
}

void reportResult(bool ok, const String &success) {
    // Never wait for a key here: SelPress would otherwise stay latched and kick
    // the user out of the MiBoxer menu (or all the way back to the app grid).
    if (ok) displaySuccess(success, false);
    else displayError(lastError, false);
    delay(ok ? 700 : 1500);
    clearStickyKeys();
}

bool sendStatus(const Capture &cap, bool on, int zone) {
    V2Info info;
    if (!decodeInfo(cap, info)) {
        lastError = "Type non gere, utilise Rejouer";
        return false;
    }

    const uint8_t n = numGroups(info.proto);
    if (zone < 0) zone = zoneOf(info);
    if (zone > n) {
        lastError = "Zone invalide (0-" + String(n) + ")";
        return false;
    }

    if (!startRadio()) return false;
    uint8_t frame[V2_LEN];
    const uint8_t arg = on ? zone : zone + n + 1;
    buildV2Frame(info.proto, info.id, V2_CMD_ON_OFF, arg, zone, frame);
    transmitFrame(RADIO_CONFIGS[V2_CONFIG], frame, V2_LEN);
    stopRadio();
    return true;
}

bool sendReplay(const Capture &cap) {
    if (!startRadio()) return false;

    V2Info info;
    if (decodeInfo(cap, info)) {
        // Fresh sequence number so the lamp does not drop it as a duplicate.
        uint8_t frame[V2_LEN];
        buildV2Frame(info.proto, info.id, info.command | (info.held ? 0x80 : 0), info.arg, info.group, frame);
        transmitFrame(RADIO_CONFIGS[V2_CONFIG], frame, V2_LEN);
    } else {
        transmitFrame(RADIO_CONFIGS[cap.config], cap.frame, cap.frameLen);
    }
    stopRadio();
    return true;
}

bool loadOrFail(const String &path, Capture &cap) {
    const bool ok = path.length() ? loadCaptureFrom(path, cap) : loadCapture(cap);
    if (!ok) lastError = "Aucune telecommande enregistree";
    return ok;
}

} // namespace

bool miboxer_send_status(bool on, int zone) {
    Capture cap;
    return loadOrFail("", cap) && sendStatus(cap, on, zone);
}

bool miboxer_send_replay() {
    Capture cap;
    return loadOrFail("", cap) && sendReplay(cap);
}

void miboxer_file_status(const String &path, bool on) {
    Capture cap;
    const bool ok = loadOrFail(path, cap) && sendStatus(cap, on, -1);
    reportResult(ok, on ? "Commande ON envoyee" : "Commande OFF envoyee");
}

void miboxer_file_replay(const String &path) {
    Capture cap;
    reportResult(loadOrFail(path, cap) && sendReplay(cap), "Commande rejouee");
}

void miboxer_menu() {
    int index = 0;
    while (true) {
        std::vector<Option> options = {
            {"Capturer telecommande", miboxer_capture    },
            {"Allumer",               miboxer_turn_on    },
            {"Eteindre",              miboxer_turn_off   },
            {"Rejouer capture",       miboxer_replay_last},
            {"Telecommande sauvee",   miboxer_show_saved },
            {"Back",                  []() {}            },
        };
        index = loopOptions(options, MENU_TYPE_SUBMENU, "MiBoxer", index);
        if (index < 0 || index == (int)options.size() - 1) return;
    }
}

String miboxer_last_error() { return lastError; }

String miboxer_describe_saved() {
    Capture cap;
    if (!loadCapture(cap)) return "Aucune telecommande enregistree";
    return describe(cap);
}

void miboxer_capture() {
    showCaptureScreen(nullptr, "Demarrage radio...");
    if (!startRadio()) {
        displayError(lastError, true);
        return;
    }
    showCaptureScreen(nullptr, "");

    Capture last;
    uint8_t configIndex = 0;
    while (!check(EscPress)) {
        if (last.valid && check(SelPress)) {
            if (saveCapture(last)) displaySuccess("Telecommande enregistree", false);
            else displayError("Echec ecriture fichier", false);
            delay(700);
            clearStickyKeys();
            showCaptureScreen(&last, "");
        }

        const MiBoxerRadioConfig &cfg = RADIO_CONFIGS[configIndex];
        setupRadio(cfg);
        NRFradio.setChannel(2 + cfg.channels[0]);
        NRFradio.startListening();

        const uint32_t start = millis();
        while (millis() - start < LISTEN_SLICE_MS) {
            Capture cap;
            if (receiveFrame(cfg, cap, configIndex)) {
                const bool changed = !last.valid || last.config != cap.config ||
                                     memcmp(last.frame, cap.frame, cap.frameLen) != 0;
                if (changed) {
                    last = cap;
                    Serial.println("[MiBoxer] " + describe(cap) + " raw " + toHex(cap.frame, cap.frameLen));
                    showCaptureScreen(&last, "");
                }
                // The PL1167 emulation needs a clean re-arm after each packet.
                setupRadio(cfg);
                NRFradio.setChannel(2 + cfg.channels[0]);
                NRFradio.startListening();
            }
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        configIndex = (configIndex + 1) % NUM_CONFIGS;
    }
    stopRadio();
    delay(200);
}

void miboxer_turn_on() { reportResult(miboxer_send_status(true), "Commande ON envoyee"); }

void miboxer_turn_off() { reportResult(miboxer_send_status(false), "Commande OFF envoyee"); }

void miboxer_replay_last() { reportResult(miboxer_send_replay(), "Commande rejouee"); }

void miboxer_show_saved() {
    drawMainBorderWithTitle("MiBoxer");
    padprintln("");
    padprintln(miboxer_describe_saved());
    padprintln("");
    padprintln("Fichier: " + String(CAPTURE_FILE));
    delay(300);
    while (!check(AnyKeyPress)) vTaskDelay(pdMS_TO_TICKS(10));
    clearStickyKeys();
}
