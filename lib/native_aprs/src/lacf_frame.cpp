#include "lacf_frame.h"
#include <algorithm>
#include <cstring>
#include <functional>
#include "hb3.h"
#include "tocall_dev2.h"

#ifdef ESP_PLATFORM
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#endif

namespace LACF {

    namespace {
        constexpr int ERR_NOT_STARTED = -100;
        constexpr int ERR_TUPLES = -101;
        bool ready = false;

#ifdef ESP_PLATFORM
        constexpr uint32_t STACK_BYTES = 20480;
        TaskHandle_t worker = nullptr;
        SemaphoreHandle_t requestLock = nullptr;
        SemaphoreHandle_t finished = nullptr;
        const std::function<void()>* job = nullptr;

        void workerLoop(void*) {
            for (;;) {
                ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
                (*job)();
                xSemaphoreGive(finished);
            }
        }

        void run(const std::function<void()>& work) {
            xSemaphoreTake(requestLock, portMAX_DELAY);
            job = &work;
            xTaskNotifyGive(worker);
            xSemaphoreTake(finished, portMAX_DELAY);
            xSemaphoreGive(requestLock);
        }
#else
        void run(const std::function<void()>& work) { work(); }
#endif

        // Tuples sorted by index; those the mask cannot name are left out.
        bool toReference(const std::vector<NATIVE_APRS::RxtTuple>& tuples, hb3_rxt_t& rxt, size_t* dropped) {
            std::vector<NATIVE_APRS::RxtTuple> sorted(tuples);
            std::sort(sorted.begin(), sorted.end(), [](const NATIVE_APRS::RxtTuple& a, const NATIVE_APRS::RxtTuple& b) {
                return a.index < b.index;
            });
            std::memset(&rxt, 0, sizeof rxt);
            size_t skipped = 0;
            for (const auto& tuple : sorted) {
                if (tuple.index > MAX_TUPLE_INDEX) { skipped++; continue; }
                if (rxt.n >= HB3_MAX_TUPLES || (rxt.n && rxt.idx[rxt.n - 1] == tuple.index)) return false;
                for (int k = 0; k < 4; k++) {
                    if (static_cast<uint8_t>(tuple.tuple[k]) < 33) return false;
                    rxt.t[rxt.n][k] = static_cast<uint8_t>(tuple.tuple[k]) - 33;
                }
                rxt.idx[rxt.n++] = tuple.index;
            }
            if (dropped != nullptr) *dropped = skipped;
            return true;
        }
    }

    bool start() {
        if (ready) return true;
#ifdef ESP_PLATFORM
        requestLock = xSemaphoreCreateMutex();
        finished = xSemaphoreCreateBinary();
        if (requestLock == nullptr || finished == nullptr) return false;
        if (hb3_set_list(DEV2_DESTINATIONS, DEV2_COUNT) != DEV2_COUNT) return false;
        if (xTaskCreatePinnedToCore(workerLoop, "lacf", STACK_BYTES, nullptr, 1, &worker, 1) != pdPASS) return false;
#else
        if (hb3_set_list(DEV2_DESTINATIONS, DEV2_COUNT) != DEV2_COUNT) return false;
#endif
        ready = true;
        return true;
    }

    bool isFrame(const uint8_t* data, size_t size) {
        return size >= 4 && data[0] == 0x3c && data[1] == 0xff && data[2] == 0x03;
    }

    int decode(const uint8_t* data, size_t size, std::string& tnc2,
               std::vector<NATIVE_APRS::RxtTuple>& tuples, Info* info) {
        tnc2.clear();
        tuples.clear();
        if (!ready) return ERR_NOT_STARTED;
        int result = 0;
        hb3_info_t decoded;
        char text[700];
        std::memset(&decoded, 0, sizeof decoded);
        run([&]() { result = hb3_decode(data, size, text, sizeof text, &decoded); });
        if (result <= 0) return result == 0 ? HB3_ERR_CONTENT : result;
        tnc2.assign(text, static_cast<size_t>(result));
        size_t incomplete = 0;
        if (decoded.has_rxt) {
            for (int i = 0; i < decoded.rxt.n; i++) {
                bool measured = true;
                for (unsigned k = 0; k < 4; ++k)
                    if (hb3_rxt_state(decoded.rxt.t[i], k) != HB3_MEASURED) measured = false;
                if (!measured) { ++incomplete; continue; }
                NATIVE_APRS::RxtTuple tuple;
                tuple.index = decoded.rxt.idx[i];
                for (int k = 0; k < 4; k++) tuple.tuple[k] = static_cast<char>(decoded.rxt.t[i][k] + 33);
                tuples.push_back(tuple);
            }
        }
        if (info != nullptr) {
            info->kind = decoded.kind;
            info->cc = decoded.cc;
            info->version = decoded.ver;
            info->payloadLength = decoded.payload_len;
            info->hasCapability = decoded.has_cap;
            std::memcpy(info->capability, decoded.cap, sizeof info->capability);
            info->incompleteTuples = incomplete;
        }
        return result;
    }

    bool relayHeader(const uint8_t* data, size_t size, std::string& header, std::string& identity) {
        header.clear();
        identity.clear();
        if (!ready || !isFrame(data, size)) return false;
        int n = 0;
        hb3_info_t layout{};
        char text[700];
        run([&]() {
            const int error = hb3_decode(data, size, text, sizeof text, nullptr);
            // FRONT also covers malformed addresses. The structural decoder
            // only relaxes unassigned codes, and rechecks the CRC and payload.
            if (error == HB3_ERR_VERSION || error == HB3_ERR_FRONT)
                n = hb3_decode_front(data, size, text, sizeof text, &layout);
        });
        if (n <= 0) return false;
        header.assign(text, n);
        // Keep the protected bytes only. A copy via another path is a duplicate.
        identity = hex(data + 4, layout.path_start - 4) + "/" +
                   hex(data + layout.front_len, layout.content_start - layout.front_len + layout.content_len);
        return true;
    }

    const char* reason(int code) {
        if (code == ERR_NOT_STARTED) return "codec not started";
        if (code == ERR_TUPLES) return "invalid tuple";
        return hb3_reason(code);
    }

    bool pathAllowed(const std::string& tnc2) {
        return hb3_path_ok(tnc2.data(), tnc2.size()) != 0;
    }

    bool capability(int role, int sf, long bandwidth, int cr, int power, long frequency,
                    uint8_t out[4]) {
        const int bw = bandwidth == 62500 ? 0 : bandwidth == 125000 ? 1 :
                       bandwidth == 250000 ? 2 : bandwidth == 500000 ? 3 : -1;
        const int id = frequency == 433775000 ? 1 : frequency == 439912500 ? 2 :
                       frequency == 434855000 ? 3 : 0;
        const int fields[] = {role, 0, sf - 5, bw, cr - 5, power, id};
        return hb3_cap_pack(fields, out) != 0;
    }

    bool encode(const std::string& tnc2, const std::vector<NATIVE_APRS::RxtTuple>& tuples,
                std::vector<uint8_t>& out, size_t* dropped, const uint8_t* capabilityBytes) {
        out.clear();
        hb3_rxt_t rxt;
        if (!ready || !toReference(tuples, rxt, dropped)) return false;
        uint8_t frame[MAX_FRAME];
        size_t size = 0;
        run([&]() { size = hb3_encode_cap(tnc2.data(), tnc2.size(), rxt.n ? &rxt : nullptr, capabilityBytes, frame, sizeof frame, nullptr); });
        if (size == 0) return false;
        out.assign(frame, frame + size);
        return true;
    }

    bool rewrite(const std::vector<uint8_t>& received, const std::string& tnc2,
                 const std::string& relayCall, const std::string& localValues,
                 std::vector<uint8_t>& out, bool* tupleSent, bool relayOnly) {
        out.clear();
        if (tupleSent) *tupleSent = false;
        if (!ready || !isFrame(received.data(), received.size()) ||
            (!localValues.empty() && localValues.size() != 4)) return false;
        uint8_t tuple[4], frame[MAX_FRAME];
        for (size_t i = 0; i < localValues.size(); ++i) {
            unsigned char value = localValues[i];
            if (value < 33 || value > 122) return false;
            tuple[i] = value - 33;
        }
        size_t size = 0;
        run([&]() {
            auto relay = relayOnly ? hb3_relay_to_passthrough : hb3_relay_to;
            size = relay(received.data(), received.size(), tnc2.data(), tnc2.size(),
                                relayCall.c_str(), localValues.empty() ? nullptr : tuple, frame, sizeof frame);
        });
        if (!size) return false;
        out.assign(frame, frame + size);
        if (tupleSent && !localValues.empty() && (frame[3] & 8)) {
            const size_t pos = tnc2.find("," + relayCall + "*");
            if (pos < tnc2.find(':')) {
                const auto index = std::count(tnc2.begin(), tnc2.begin() + pos, ',');
                *tupleSent = index <= MAX_TUPLE_INDEX && (out.back() & (1u << index));
            }
        }
        return true;
    }

    std::string hex(const uint8_t* data, size_t size) {
        static const char digits[] = "0123456789abcdef";
        std::string text;
        text.reserve(size * 2);
        for (size_t i = 0; i < size; i++) {
            text.push_back(digits[data[i] >> 4]);
            text.push_back(digits[data[i] & 15]);
        }
        return text;
    }

    size_t stackUnusedBytes() {
#ifdef ESP_PLATFORM
        if (worker != nullptr) return uxTaskGetStackHighWaterMark(worker);
#endif
        return 0;
    }
}
