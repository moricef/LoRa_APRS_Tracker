/* Copyright (C) 2025 Ricardo Guzman - CA2RXU
 * 
 * This file is part of LoRa APRS Tracker.
 * 
 * LoRa APRS Tracker is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or 
 * (at your option) any later version.
 * 
 * LoRa APRS Tracker is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 * 
 * You should have received a copy of the GNU General Public License
 * along with LoRa APRS Tracker. If not, see <https://www.gnu.org/licenses/>.
 */

#include <esp_log.h>
#include <APRSPacketLib.h>
#include <algorithm>
#include <utility>
#include <vector>
#include <map>
#include <set>
#include <dirent.h>
#include <sys/stat.h>
#include "notification_utils.h"
#include "bluetooth_utils.h"
#include "storage_utils.h"
#include "psram_allocator.h"   // PSRAMAllocator (cache d'apercus en PSRAM)
#include "winlink_utils.h"
#include "configuration.h"
#include "lacf_tracker.h"
#include "board_pinout.h"
#include "lora_utils.h"
#include "ble_utils.h"
#include "msg_utils.h"
#include "station_utils.h"
#include "gps_utils.h"
#include "display.h"
#include "mice_utils.h"
#include "shared_spi_guard.h"
#include "reply_ack_utils.h"
#ifdef USE_LVGL_UI
#include "lvgl_ui.h"
#include "ui_dashboard.h"
#include "ui_messaging.h"
#endif


// POSIX VFS adapter for the newer message workflows that still use Stream-style reads.
class VfsFile {
public:
    VfsFile(FILE* file = nullptr) : file_(file) {}
    ~VfsFile() { close(); }
    VfsFile(const VfsFile&) = delete;
    VfsFile& operator=(const VfsFile&) = delete;
    VfsFile& operator=(FILE* file) { close(); file_ = file; return *this; }
    explicit operator bool() const { return file_ != nullptr; }
    bool available() {
        if (!file_) return false;
        int ch = fgetc(file_);
        if (ch == EOF) return false;
        ungetc(ch, file_);
        return true;
    }
    String readStringUntil(char delimiter) {
        String result;
        if (!file_) return result;
        for (int ch; (ch = fgetc(file_)) != EOF && ch != delimiter;) result += (char)ch;
        return result;
    }
    size_t println(const String& line) {
        if (!file_) return 0;
        return fprintf(file_, "%s\n", line.c_str()) > 0 ? line.length() + 1 : 0;
    }
    size_t write(const uint8_t* data, size_t size) {
        return file_ ? fwrite(data, 1, size, file_) : 0;
    }
    size_t size() {
        if (!file_) return 0;
        long pos = ftell(file_);
        if (pos < 0 || fseek(file_, 0, SEEK_END) != 0) return 0;
        long end = ftell(file_);
        fseek(file_, pos, SEEK_SET);
        return end > 0 ? (size_t)end : 0;
    }
    bool seek(size_t pos) { return file_ && fseek(file_, (long)pos, SEEK_SET) == 0; }
    void close() { if (file_) { fclose(file_); file_ = nullptr; } }
private:
    FILE* file_;
};

extern Beacon               *currentBeacon;
extern Configuration        Config;

extern int                  menuDisplay;
extern uint32_t             menuTime;

extern bool                 messageLed;
extern uint32_t             messageLedTime;

extern bool                 digipeaterActive;

extern int                  ackRequestNumber;

extern uint32_t             lastTxTime;

extern uint8_t              winlinkStatus;
extern uint32_t             lastChallengeTime;

extern bool                 wxRequestStatus;
extern uint32_t             wxRequestTime;

extern APRSPacket           lastReceivedPacket;

extern bool                 SleepModeActive;

static const char *TAG = "MSG";

String  lastMessageSaved        = "";
int     numAPRSMessages         = 0;
int     numWLNKMessages         = 0;
bool    noAPRSMsgWarning        = false;
bool    noWLNKMsgWarning        = false;
String  lastHeardTracker        = "NONE";
bool    unreadStateLoaded       = false;
int     unreadWLNKMessages      = 0;

struct UnreadConversation {
    String callsign;
    int count;
};
std::vector<UnreadConversation> unreadAPRSConversations;

// Duplicate message detection buffer (30 second window)
struct RecentMessage {
    String sender;
    String content;
    uint32_t timestamp;
};
std::vector<RecentMessage> recentMessagesBuffer;
const uint32_t MSG_DEDUP_WINDOW_MS = 30000;  // 30 seconds

std::vector<String>             loadedAPRSMessages;
std::vector<String>             loadedWLNKMails;
std::vector<String>             outputMessagesBuffer;
std::vector<String>             outputAckRequestBuffer;
std::vector<Packet15SegBuffer>  packet15SegBuffer;

int         ackRequestNumber    = random(1, REPLY_ACK_Utils::MESSAGE_NUMBER_SLOTS + 1);
bool        ackRequestState     = false;
String      ackCallsignRequest  = "";
String      ackNumberRequest    = "";
uint32_t    lastMsgRxTime       = millis();
uint32_t    lastRetryTime       = millis();

bool        messageLed          = false;
uint32_t    messageLedTime      = millis();


namespace MSG_Utils {

    // Last reply-ack message number received from each peer, piggybacked
    // as AA on our next message to it. Bounded: oldest peer dropped first.
    static const size_t REPLY_ACK_PEERS = 8;
    static std::vector<std::pair<String, String>> replyAckPeers;

    static void observeReplyAck(const String& station, const String& number) {
        for (auto it = replyAckPeers.begin(); it != replyAckPeers.end(); ++it) {
            if (it->first == station) {
                replyAckPeers.erase(it);
                break;
            }
        }
        if (replyAckPeers.size() >= REPLY_ACK_PEERS) replyAckPeers.erase(replyAckPeers.begin());
        replyAckPeers.push_back(std::make_pair(station, number));
    }

    // Once our message carrying AA is acked, the peer has its ack: later
    // messages go out as "{MM}" again (replyacks.txt: AA is the outstanding ack).
    static void clearReplyAck(const String& station) {
        for (auto it = replyAckPeers.begin(); it != replyAckPeers.end(); ++it) {
            if (it->first == station) {
                replyAckPeers.erase(it);
                return;
            }
        }
    }

    static String pendingReplyAck(const String& station) {
        for (const auto& entry : replyAckPeers) {
            if (entry.first == station) return entry.second;
        }
        return "";
    }

    static void notifyUnreadChanged() {
        #ifdef USE_LVGL_UI
        UIDashboard::refreshMessageBadge();
        UIMessaging::refreshUnreadBadges();
        #endif
    }

    static void saveUnreadAPRSState() {
        SharedSpiGuard spiGuard(pdMS_TO_TICKS(2000));
        if (!spiGuard.acquired()) return;

        STORAGE_Utils::removeFile("/unread_aprs.txt");

        VfsFile file = STORAGE_Utils::openFile("/unread_aprs.txt", FILE_WRITE);
        if (!file) {
            ESP_LOGW(TAG, "Failed to save APRS unread state");
            return;
        }

        for (const auto& entry : unreadAPRSConversations) {
            if (entry.count > 0) {
                file.println(entry.callsign + "," + String(entry.count));
            }
        }
        file.close();
    }

    static void saveUnreadWLNKState() {
        SharedSpiGuard spiGuard(pdMS_TO_TICKS(2000));
        if (!spiGuard.acquired()) return;

        STORAGE_Utils::removeFile("/unread_wlnk.txt");

        if (unreadWLNKMessages <= 0) {
            return;
        }

        VfsFile file = STORAGE_Utils::openFile("/unread_wlnk.txt", FILE_WRITE);
        if (!file) {
            ESP_LOGW(TAG, "Failed to save Winlink unread state");
            return;
        }

        file.println(String(unreadWLNKMessages));
        file.close();
    }

    static void loadUnreadState() {
        if (unreadStateLoaded) {
            return;
        }

        SharedSpiGuard spiGuard(pdMS_TO_TICKS(2000));
        if (!spiGuard.acquired()) return;

        unreadAPRSConversations.clear();
        unreadWLNKMessages = 0;

        VfsFile aprsFile = STORAGE_Utils::openFile("/unread_aprs.txt", "r");
        if (aprsFile) {
            while (aprsFile.available()) {
                String line = aprsFile.readStringUntil('\n');
                line.trim();
                int comma = line.indexOf(',');
                if (comma > 0) {
                    String callsign = line.substring(0, comma);
                    int count = line.substring(comma + 1).toInt();
                    callsign.trim();
                    if (callsign.length() > 0 && count > 0) {
                        unreadAPRSConversations.push_back({callsign, count});
                    }
                }
            }
            aprsFile.close();
        }

        VfsFile wlnkFile = STORAGE_Utils::openFile("/unread_wlnk.txt", "r");
        if (wlnkFile) {
            String line = wlnkFile.readStringUntil('\n');
            line.trim();
            unreadWLNKMessages = std::max(0, (int)line.toInt());
            wlnkFile.close();
        }

        unreadStateLoaded = true;
    }

    static int countIncomingMessagesForContact(const String& callsign) {
        std::vector<String> messages = getMessagesForContact(callsign);
        int count = 0;

        for (const auto& message : messages) {
            int firstComma = message.indexOf(',');
            int secondComma = message.indexOf(',', firstComma + 1);
            if (firstComma > 0 && secondComma > firstComma) {
                String direction = message.substring(firstComma + 1, secondComma);
                if (direction == "IN") {
                    count++;
                }
            }
        }

        return count;
    }

    static void clampUnreadConversation(const String& callsign) {
        loadUnreadState();
        int availableIncoming = countIncomingMessagesForContact(callsign);

        for (auto it = unreadAPRSConversations.begin(); it != unreadAPRSConversations.end(); ++it) {
            if (it->callsign == callsign) {
                if (availableIncoming <= 0) {
                    unreadAPRSConversations.erase(it);
                } else if (it->count > availableIncoming) {
                    it->count = availableIncoming;
                }
                saveUnreadAPRSState();
                notifyUnreadChanged();
                return;
            }
        }
    }

    static void incrementUnreadConversation(const String& callsign) {
        loadUnreadState();

        for (auto& entry : unreadAPRSConversations) {
            if (entry.callsign == callsign) {
                entry.count++;
                saveUnreadAPRSState();
                notifyUnreadChanged();
                return;
            }
        }

        unreadAPRSConversations.push_back({callsign, 1});
        saveUnreadAPRSState();
        notifyUnreadChanged();
    }

    static void incrementUnreadWLNK() {
        loadUnreadState();
        unreadWLNKMessages++;
        saveUnreadWLNKState();
        notifyUnreadChanged();
    }

    static void touchConversationOrder(const String& callsign) {
        SharedSpiGuard spiGuard(pdMS_TO_TICKS(2000));
        if (!spiGuard.acquired()) return;

        std::vector<String> ordered;
        ordered.push_back(callsign);

        VfsFile readFile = STORAGE_Utils::openFile("/conversations_order.txt", "r");
        if (readFile) {
            while (readFile.available()) {
                String line = readFile.readStringUntil('\n');
                line.trim();
                if (line.length() > 0 && line != callsign) {
                    ordered.push_back(line);
                }
            }
            readFile.close();
        }

        STORAGE_Utils::removeFile("/conversations_order.txt");
        VfsFile writeFile = STORAGE_Utils::openFile("/conversations_order.txt", FILE_WRITE);
        if (!writeFile) {
            ESP_LOGW(TAG, "Failed to save conversation order");
            return;
        }

        for (const auto& entry : ordered) {
            writeFile.println(entry);
        }
        writeFile.close();
    }

    static bool rewriteLinesFile(const String& filename, const std::vector<String>& lines) {
        SharedSpiGuard spiGuard(pdMS_TO_TICKS(2000));
        if (!spiGuard.acquired()) return false;

        STORAGE_Utils::removeFile(filename);
        if (lines.empty()) {
            return true;
        }

        VfsFile file = STORAGE_Utils::openFile(filename, FILE_WRITE);
        if (!file) {
            ESP_LOGE(TAG, "Failed to rewrite %s", filename.c_str());
            return false;
        }

        String chunk;
        chunk.reserve(2048);
        bool ok = true;
        for (const String& line : lines) {
            const size_t needed = line.length() + 1;
            if (chunk.length() > 0 && chunk.length() + needed > 2048) {
                ok = file.write((const uint8_t*)chunk.c_str(), chunk.length()) == chunk.length();
                chunk = "";
                if (!ok) {
                    break;
                }
            }
            chunk += line;
            chunk += '\n';
        }

        if (ok && chunk.length() > 0) {
            ok = file.write((const uint8_t*)chunk.c_str(), chunk.length()) == chunk.length();
        }
        file.close();
        return ok;
    }

    // Clean old entries from deduplication buffer
    static void cleanRecentMessagesBuffer() {
        uint32_t now = millis();
        while (!recentMessagesBuffer.empty() &&
               (now - recentMessagesBuffer[0].timestamp) > MSG_DEDUP_WINDOW_MS) {
            recentMessagesBuffer.erase(recentMessagesBuffer.begin());
        }
    }

    // Check if message is duplicate (within 30-second window)
    static bool isDuplicateMessage(const String& sender, const String& content) {
        cleanRecentMessagesBuffer();

        for (const auto& msg : recentMessagesBuffer) {
            if (msg.sender == sender && msg.content == content) {
                ESP_LOGD(TAG, "Duplicate detected: %s from %s", content.c_str(), sender.c_str());
                return true;
            }
        }

        // Add to buffer
        RecentMessage newMsg;
        newMsg.sender = sender;
        newMsg.content = content;
        newMsg.timestamp = millis();
        recentMessagesBuffer.push_back(newMsg);

        return false;
    }

    bool warnNoAPRSMessages() {
        return noAPRSMsgWarning;
    }

    bool warnNoWLNKMails() {
        return noWLNKMsgWarning;
    }

    const String getLastHeardTracker() {
        return lastHeardTracker;
    }

    int getNumAPRSMessages() {
        return numAPRSMessages;
    }

    int getNumWLNKMails() {
        return numWLNKMessages;
    }

    int getUnreadAPRSCount() {
        loadUnreadState();
        int count = 0;
        for (const auto& entry : unreadAPRSConversations) {
            count += entry.count;
        }
        return count;
    }

    int getUnreadWLNKCount() {
        loadUnreadState();
        return unreadWLNKMessages;
    }

    int getUnreadMessagesCount() {
        return getUnreadAPRSCount() + getUnreadWLNKCount();
    }

    int getUnreadConversationCount(const String& callsign) {
        loadUnreadState();
        for (const auto& entry : unreadAPRSConversations) {
            if (entry.callsign == callsign) {
                return entry.count;
            }
        }
        return 0;
    }

    void markConversationRead(const String& callsign) {
        loadUnreadState();
        bool changed = false;

        for (auto it = unreadAPRSConversations.begin(); it != unreadAPRSConversations.end();) {
            if (it->callsign == callsign) {
                it = unreadAPRSConversations.erase(it);
                changed = true;
            } else {
                ++it;
            }
        }

        if (changed) {
            saveUnreadAPRSState();
            if (Config.notification.ledMessage && getUnreadMessagesCount() == 0) {
                messageLed = false;
            }
            notifyUnreadChanged();
        }
    }

    void markWLNKRead() {
        loadUnreadState();
        if (unreadWLNKMessages > 0) {
            unreadWLNKMessages = 0;
            saveUnreadWLNKState();
            if (Config.notification.ledMessage && getUnreadMessagesCount() == 0) {
                messageLed = false;
            }
            notifyUnreadChanged();
        }
    }

    std::vector<String>& getLoadedAPRSMessages() {
        return loadedAPRSMessages;
    }

    std::vector<String>& getLoadedWLNKMails() {
        return loadedWLNKMails;
    }

    // Save message to conversation file (per-contact)
    // Format: TIMESTAMP,DIRECTION,MESSAGE
    static void saveConversationLine(const String& callsign, const String& message, const String& direction);

    void saveToConversation(const String& callsign, const String& message, bool outgoing) {
        saveConversationLine(callsign, message, outgoing ? "OUT" : "IN");
    }

    // "TIMESTAMP,ACK,MM": the peer acknowledged our message number MM. Not a
    // bubble: the conversation marks the outgoing "text{MM" line as delivered.
    static void markAcked(const String& station, const String& number) {
        if (number.length() > 0) saveConversationLine(station, number, "ACK");
        clearReplyAck(station);
    }

    static void saveConversationLine(const String& callsign, const String& message, const String& direction) {
        SharedSpiGuard spiGuard(pdMS_TO_TICKS(2000));
        if (!spiGuard.acquired()) {
            ESP_LOGW(TAG, "SPI bus busy, conversation not saved");
            return;
        }

        // Ensure /conversations directory exists
        if (!STORAGE_Utils::fileExists("/conversations")) {
            bool created = STORAGE_Utils::sdMkdir("/conversations");
            ESP_LOGI(TAG, "Created /conversations directory: %s", created ? "OK" : "FAILED");
            if (!created) {
                ESP_LOGE(TAG, "Failed to create /conversations directory");
                return;
            }
            if (!STORAGE_Utils::fileExists("/conversations")) {
                ESP_LOGE(TAG, "Directory /conversations not found after creation");
                return;
            }
        }

        // Sanitize callsign for filename (remove SSID dashes, etc)
        String filename = "/conversations/" + callsign + ".txt";

        // Deduplication: check if last message is identical (same direction + content)
        // This prevents saving duplicate messages from retransmissions (up to 10 per APRS spec)
        if (STORAGE_Utils::fileExists(filename)) {
            FILE* readFile = STORAGE_Utils::openFile(filename, "r");
            if (readFile) {
                String lastLine = "";
                char lineBuf[512];
                while (fgets(lineBuf, sizeof(lineBuf), readFile)) {
                    size_t len = strlen(lineBuf);
                    if (len > 0 && lineBuf[len-1] == '\n') lineBuf[len-1] = '\0';
                    String line(lineBuf);
                    line.trim();
                    if (line.length() > 0) {
                        lastLine = line;
                    }
                }
                fclose(readFile);

                // Parse last line: TIMESTAMP,DIRECTION,MESSAGE
                if (lastLine.length() > 0) {
                    int firstComma = lastLine.indexOf(',');
                    int secondComma = lastLine.indexOf(',', firstComma + 1);
                    if (firstComma > 0 && secondComma > firstComma) {
                        String lastDirection = lastLine.substring(firstComma + 1, secondComma);
                        String lastMessage = lastLine.substring(secondComma + 1);

                        if (lastDirection == direction && lastMessage == message) {
                            ESP_LOGD(TAG, "Duplicate message skipped for %s", callsign.c_str());
                            return;  // Skip duplicate
                        }
                    }
                }
            }
        }

        ESP_LOGD(TAG, "Saving to: %s", filename.c_str());

        // Build message line: timestamp,direction,content
        uint32_t timestamp = millis() / 1000;  // Uptime in seconds
        String line = String(timestamp) + "," + direction + "," + message;

        FILE* conversationFile = STORAGE_Utils::openFile(filename, "a");
        if (!conversationFile) {
            ESP_LOGE(TAG, "Failed to open conversation file: %s", filename.c_str());
            return;
        }

        fprintf(conversationFile, "%s\n", line.c_str());
        fclose(conversationFile);
        touchConversationOrder(callsign);
        ESP_LOGI(TAG, "Saved %s message to %s", direction.c_str(), filename.c_str());
    }

    // Get list of callsigns with active conversations, sorted by last message time
    // ---- Cache d'apercus de conversations (PSRAM) ----------------------------
    // Construire la liste des conversations lisait chaque fichier en entier pour
    // n'en garder que la derniere ligne : des centaines d'ouvertures SD et des
    // milliers d'allocations String a chaque entree d'ecran (~1 min chez un
    // utilisateur ayant beaucoup de correspondants).
    //
    // On garde ici, par conversation, l'apercu deja tronque et le mtime du
    // fichier. Un fichier inchange n'est plus relu du tout. En cas de miss, seule
    // la FIN du fichier est lue (seek), pas son integralite.
    //
    // POD volontairement : un String allouerait sur le tas DRAM, ce qui annulerait
    // l'interet de PSRAMAllocator.
    struct ConvPreview {
        char callsign[16];
        char content[32];   // contenu deja tronque a 30 caracteres + nul
        time_t mtime;
    };
    static std::vector<ConvPreview, PSRAMAllocator<ConvPreview>> convPreviewCache;

    static const size_t CONV_TAIL_BYTES = 256;   // suffit largement pour une ligne

    // Lit la derniere ligne non vide d'un fichier de conversation.
    // On se positionne sur les derniers octets pour eviter de parcourir tout le
    // fichier ; si ce fragment ne contient aucune ligne complete (message unique
    // tres long), on relit depuis le debut.
    static bool isAckLine(const String& line) {
        int c1 = line.indexOf(',');
        return c1 > 0 && line.substring(c1 + 1, c1 + 5) == "ACK,";
    }

    static String readLastLine(const String& filename) {
        SharedSpiGuard spiGuard(pdMS_TO_TICKS(2000));
        if (!spiGuard.acquired()) return String();

        VfsFile f = STORAGE_Utils::openFile(filename, "r");
        if (!f) return String();

        size_t sz = f.size();
        if (sz > CONV_TAIL_BYTES) f.seek(sz - CONV_TAIL_BYTES);

        String line, last;
        while (f.available()) {
            line = f.readStringUntil('\n');
            line.trim();
            if (line.length() > 0 && !isAckLine(line)) last = line;
        }

        // Repli : le fragment de fin etait inexploitable
        if (last.length() == 0 && sz > CONV_TAIL_BYTES) {
            f.seek(0);
            while (f.available()) {
                line = f.readStringUntil('\n');
                line.trim();
                if (line.length() > 0 && !isAckLine(line)) last = line;
            }
        }
        f.close();
        return last;
    }

    // Extrait le contenu (apres la 2e virgule) de la derniere ligne non vide,
    // tronque a 30 caracteres comme le fait l'affichage.
    static void extractPreview(const String& line, char* out, size_t outSize) {
        out[0] = '\0';
        int c1 = line.indexOf(',');
        if (c1 < 0) return;
        int c2 = line.indexOf(',', c1 + 1);
        if (c2 < 0) return;
        String content = line.substring(c2 + 1);
        content.trim();
        if (content.length() > 30) {
            content = content.substring(0, 27) + "...";
        }
        strncpy(out, content.c_str(), outSize - 1);
        out[outSize - 1] = '\0';
    }

    const char* getConversationPreview(const String& callsign, time_t mtime) {
        // Retourne un buffer statique et non un pointeur dans convPreviewCache :
        // un push_back peut reallouer le vecteur et invalider les pointeurs rendus.
        static char previewOut[32];
        previewOut[0] = '\0';

        String filename = "/conversations/" + callsign + ".txt";

        for (auto& e : convPreviewCache) {
            if (callsign.equals(e.callsign)) {
                if (e.mtime != mtime) {   // fichier modifie : relire seulement la fin
                    String last = readLastLine(filename);
                    e.content[0] = '\0';
                    if (last.length() > 0) extractPreview(last, e.content, sizeof(e.content));
                    e.mtime = mtime;
                }
                strncpy(previewOut, e.content, sizeof(previewOut) - 1);
                previewOut[sizeof(previewOut) - 1] = '\0';
                return previewOut;
            }
        }

        ConvPreview e;
        strncpy(e.callsign, callsign.c_str(), sizeof(e.callsign) - 1);
        e.callsign[sizeof(e.callsign) - 1] = '\0';
        e.content[0] = '\0';
        e.mtime = mtime;

        String last = readLastLine(filename);
        if (last.length() > 0) extractPreview(last, e.content, sizeof(e.content));

        convPreviewCache.push_back(e);
        strncpy(previewOut, e.content, sizeof(previewOut) - 1);
        previewOut[sizeof(previewOut) - 1] = '\0';
        return previewOut;
    }

    // Chemin POSIX du dossier des conversations, selon le support monte.
    // SD.begin() monte sur "/sd", LittleFS.begin() sur "/littlefs" ; STORAGE_Utils
    // prefixe "/LoRa_Tracker/Messages" aux chemins relatifs sur SD uniquement.
    static const char* conversationsDirPath() {
        return STORAGE_Utils::isSDAvailable()
                 ? "/sd/LoRa_Tracker/Messages/conversations"
                 : "/littlefs/conversations";
    }

    std::vector<String> getConversationsList(std::vector<time_t>* outMtimes) {
        SharedSpiGuard spiGuard(pdMS_TO_TICKS(5000));
        std::vector<String> callsigns;
        if (!spiGuard.acquired()) return callsigns;

        // Enumeration en POSIX et non via l'API VfsFile d'Arduino : chaque
        // openNextFile() construit un VFSFileImpl qui fait un stat(), un fopen()
        // et un setvbuf() de 4 Ko, puis getLastWrite() refait un stat() complet
        // (vfs_api.cpp:295 et :369 — _getStat() ne teste pas si _stat est deja
        // rempli). On n'a besoin ici que du nom et du mtime : opendir/readdir
        // plus un seul stat les donnent sans ouvrir un seul fichier. Mesure sur
        // le materiel de N7UV : 7,3 s pour 192 conversations avec l'ancien code.
        const char* basePath = conversationsDirPath();
        DIR* dir = opendir(basePath);
        if (!dir) {
            ESP_LOGD(TAG, "No conversations directory at %s", basePath);
            return callsigns;
        }

        std::vector<std::pair<String, time_t>> conversationsWithTime;
        // basePath (~40) + separateur + d_name (jusqu a NAME_MAX = 255) + NUL
        char pathBuf[320];
        struct dirent* de;
        while ((de = readdir(dir)) != nullptr) {
            if (de->d_type == DT_DIR) continue;

            const size_t nameLen = strlen(de->d_name);
            if (nameLen <= 4) continue;
            // Comparaison d'extension a la main : <strings.h> (strcasecmp)
            // apporte aussi index(), qui masque les parametres nommes index
            // de ce fichier et produit une erreur de compilation obscure.
            const char* ext = de->d_name + nameLen - 4;
            if (ext[0] != '.' ||
                (ext[1] != 't' && ext[1] != 'T') ||
                (ext[2] != 'x' && ext[2] != 'X') ||
                (ext[3] != 't' && ext[3] != 'T')) continue;

            time_t lastWrite = 0;
            struct stat st;
            snprintf(pathBuf, sizeof(pathBuf), "%s/%s", basePath, de->d_name);
            if (stat(pathBuf, &st) == 0) {
                lastWrite = st.st_mtime;
            }

            String callsign(de->d_name);
            callsign.remove(nameLen - 4);   // retire ".txt"
            conversationsWithTime.push_back(std::make_pair(callsign, lastWrite));
            // LOGV et non LOGD : une ligne par conversation coute ~8 ms
            // d'ecriture UART bloquante a 115200, soit plusieurs secondes
            // par navigation chez un utilisateur ayant des centaines de
            // correspondants. Non compile a CORE_DEBUG_LEVEL=4.
            ESP_LOGV(TAG, "Found conversation: %s (time: %ld)", callsign.c_str(), lastWrite);
        }
        closedir(dir);

        // Sort by last modification time (most recent first)
        std::sort(conversationsWithTime.begin(), conversationsWithTime.end(),
            [](const std::pair<String, time_t>& a, const std::pair<String, time_t>& b) {
                return a.second > b.second;  // Descending order
            });

        // Index des mtimes : les deux boucles de reconciliation ci-dessous
        // etaient en O(n^2) sur des String (~37 000 comparaisons a 192 entrees).
        std::map<String, time_t> mtimeByCallsign;
        for (const auto& conv : conversationsWithTime) {
            mtimeByCallsign[conv.first] = conv.second;
        }
        std::set<String> alreadyListed;

        VfsFile orderFile = STORAGE_Utils::openFile("/conversations_order.txt", "r");
        if (orderFile) {
            while (orderFile.available()) {
                String callsign = orderFile.readStringUntil('\n');
                callsign.trim();
                if (callsign.length() > 0 &&
                    mtimeByCallsign.count(callsign) > 0 &&
                    alreadyListed.insert(callsign).second) {
                    callsigns.push_back(callsign);
                }
            }
            orderFile.close();
        }

        // Append conversations not yet present in the persisted order.
        for (const auto& conv : conversationsWithTime) {
            if (alreadyListed.insert(conv.first).second) {
                callsigns.push_back(conv.first);
            }
        }

        ESP_LOGD(TAG, "Found %d conversations (sorted by recent)", callsigns.size());

        // Expose les mtimes si l'appelant les demande (validation du cache d'apercus)
        if (outMtimes) {
            outMtimes->clear();
            outMtimes->reserve(callsigns.size());
            for (const auto& cs : callsigns) {
                auto it = mtimeByCallsign.find(cs);
                outMtimes->push_back(it != mtimeByCallsign.end() ? it->second : 0);
            }
        }
        return callsigns;
    }

    std::vector<String> getMessagesForContact(const String& callsign) {
        SharedSpiGuard spiGuard(pdMS_TO_TICKS(2000));
        std::vector<String> result;
        if (!spiGuard.acquired()) return result;

        // Read from conversation file
        String filename = "/conversations/" + callsign + ".txt";
        if (!STORAGE_Utils::fileExists(filename)) {
            ESP_LOGD(TAG, "No conversation file for %s", callsign.c_str());
            return result;
        }

        FILE* conversationFile = STORAGE_Utils::openFile(filename, "r");
        if (!conversationFile) {
            ESP_LOGW(TAG, "Failed to open conversation file for %s", callsign.c_str());
            return result;
        }

        char lineBuf[512];
        while (fgets(lineBuf, sizeof(lineBuf), conversationFile)) {
            size_t len = strlen(lineBuf);
            if (len > 0 && lineBuf[len-1] == '\n') lineBuf[len-1] = '\0';
            String line(lineBuf);
            line.trim();
            if (line.length() > 0) {
                result.push_back(line);
            }
        }
        fclose(conversationFile);

        ESP_LOGD(TAG, "Loaded %d messages for %s", result.size(), callsign.c_str());
        return result;
    }

    void loadNumMessages() {
        SharedSpiGuard spiGuard(pdMS_TO_TICKS(2000));
        if (!spiGuard.acquired()) return;

        FILE* fileToReadAPRS = STORAGE_Utils::openFile("/aprsMessages.txt", "r");
        if(!fileToReadAPRS) {
            ESP_LOGD(TAG, "No APRS messages file");
            numAPRSMessages = 0;
        } else {
            int count = 0;
            char lineBuf[512];
            while (fgets(lineBuf, sizeof(lineBuf), fileToReadAPRS)) count++;
            fclose(fileToReadAPRS);
            numAPRSMessages = count;
        }
        ESP_LOGD(TAG, "APRS Messages: %d (%s)", numAPRSMessages, STORAGE_Utils::getStorageType().c_str());

        FILE* fileToReadWLNK = STORAGE_Utils::openFile("/winlinkMails.txt", "r");
        if(!fileToReadWLNK) {
            ESP_LOGD(TAG, "No Winlink mails file");
            numWLNKMessages = 0;
        } else {
            int count = 0;
            char lineBuf[512];
            while (fgets(lineBuf, sizeof(lineBuf), fileToReadWLNK)) count++;
            fclose(fileToReadWLNK);
            numWLNKMessages = count;
        }
        ESP_LOGD(TAG, "Winlink Mails: %d", numWLNKMessages);
        loadUnreadState();
    }

    void loadMessagesFromMemory(uint8_t typeOfMessage) {
        SharedSpiGuard spiGuard(pdMS_TO_TICKS(5000));
        if (!spiGuard.acquired()) return;

        VfsFile fileToRead;
        if (typeOfMessage == 0) {  // APRS
            noAPRSMsgWarning = false;
            if (numAPRSMessages == 0) {
                noAPRSMsgWarning = true;
            } else {
                loadedAPRSMessages.clear();
                fileToRead = STORAGE_Utils::openFile("/aprsMessages.txt", "r");
            }
            if (noAPRSMsgWarning) {
                displayShow("   INFO", "", " NO APRS MSG SAVED", 1500);
            } else {
                if(!fileToRead) {
                    ESP_LOGE(TAG, "Failed to open APRS messages file for reading");
                    return;
                }
                while (fileToRead.available()) {
                    loadedAPRSMessages.push_back(fileToRead.readStringUntil('\n'));
                }
                fileToRead.close();
            }
        } else if (typeOfMessage == 1) { // WLNK
            noWLNKMsgWarning = false;
            if (numWLNKMessages == 0) {
                noWLNKMsgWarning = true;
            } else {
                loadedWLNKMails.clear();
                fileToRead = STORAGE_Utils::openFile("/winlinkMails.txt", "r");
            }
            if (noWLNKMsgWarning) {
                displayShow("   INFO", "", " NO WLNK MAILS SAVED", 1500);
            } else {
                if(!fileToRead) {
                    ESP_LOGE(TAG, "Failed to open Winlink mails file for reading");
                    return;
                }
                while (fileToRead.available()) {
                    loadedWLNKMails.push_back(fileToRead.readStringUntil('\n'));
                }
                fileToRead.close();
            }
        }
    }

    void ledNotification() {
        uint32_t currentTime = millis();
        uint32_t ledTimeDelta = currentTime - messageLedTime;
        if (messageLed) {
            if (ledTimeDelta > 5 * 1000) {
                digitalWrite(Config.notification.ledMessagePin, HIGH);
                messageLedTime = currentTime;
            } else if (ledTimeDelta > 1 * 1000) {
                digitalWrite(Config.notification.ledMessagePin, LOW);
            }
        } else if (!messageLed && digitalRead(Config.notification.ledMessagePin) == HIGH) {
            digitalWrite(Config.notification.ledMessagePin, LOW);
        }
    }

    void deleteFile(uint8_t typeOfFile) {
        SharedSpiGuard spiGuard(pdMS_TO_TICKS(5000));
        if (!spiGuard.acquired()) return;

        if (typeOfFile == 0) {  //APRS
            STORAGE_Utils::removeFile("/aprsMessages.txt");
            // Also delete all conversation files
            if (STORAGE_Utils::fileExists("/conversations")) {
                std::vector<String> files = STORAGE_Utils::listFiles(
                    STORAGE_Utils::sdPath("/LoRa_Tracker/Messages/conversations"));
                for (const String& name : files) {
                    String path = "/conversations/" + name;
                    STORAGE_Utils::removeFile(path.c_str());
                }
            }
            numAPRSMessages = 0;
            loadedAPRSMessages.clear();
            STORAGE_Utils::removeFile("/conversations_order.txt");
            STORAGE_Utils::removeFile("/unread_aprs.txt");
            unreadAPRSConversations.clear();
        } else if (typeOfFile == 1) {   //WLNK
            STORAGE_Utils::removeFile("/winlinkMails.txt");
            numWLNKMessages = 0;
            loadedWLNKMails.clear();
            STORAGE_Utils::removeFile("/unread_wlnk.txt");
            unreadWLNKMessages = 0;
        }
        if (Config.notification.ledMessage) messageLed = false;
        notifyUnreadChanged();
        ESP_LOGI(TAG, "Deleted messages file type %d", typeOfFile);
    }

    bool deleteMessageByIndex(uint8_t typeOfMessage, int index) {
        std::vector<String>* messages = nullptr;
        String filename;
        int* numMessages = nullptr;

        if (typeOfMessage == 0) {
            messages = &loadedAPRSMessages;
            filename = "/aprsMessages.txt";
            numMessages = &numAPRSMessages;
        } else if (typeOfMessage == 1) {
            messages = &loadedWLNKMails;
            filename = "/winlinkMails.txt";
            numMessages = &numWLNKMessages;
        } else {
            return false;
        }

        if (index < 0 || index >= (int)messages->size()) {
            loadMessagesFromMemory(typeOfMessage);
        }

        if (index < 0 || index >= (int)messages->size()) {
            ESP_LOGW(TAG, "Invalid message index %d", index);
            return false;
        }

        // Remove message from vector
        messages->erase(messages->begin() + index);
        (*numMessages)--;

        if (!rewriteLinesFile(filename, *messages)) {
            ESP_LOGW(TAG, "Message delete kept RAM state but failed to persist %s", filename.c_str());
        }

        ESP_LOGI(TAG, "Deleted message %d, %d remaining", index, messages->size());
        if (typeOfMessage == 1) {
            loadUnreadState();
            if (unreadWLNKMessages > (int)messages->size()) {
                unreadWLNKMessages = messages->size();
                saveUnreadWLNKState();
                notifyUnreadChanged();
            }
        }
        return true;
    }

    bool deleteConversation(const String& callsign) {
        SharedSpiGuard spiGuard(pdMS_TO_TICKS(5000));
        if (!spiGuard.acquired()) return false;

        String cleanCallsign = callsign;
        cleanCallsign.trim();
        if (cleanCallsign.length() == 0) {
            ESP_LOGW(TAG, "Cannot delete conversation with empty callsign");
            return false;
        }

        bool changed = false;
        String filename = "/conversations/" + cleanCallsign + ".txt";
        if (STORAGE_Utils::fileExists(filename)) {
            STORAGE_Utils::removeFile(filename.c_str());
            changed = true;
        }

        std::vector<String> ordered;
        bool orderChanged = false;
        VfsFile readFile = STORAGE_Utils::openFile("/conversations_order.txt", "r");
        if (readFile) {
            while (readFile.available()) {
                String line = readFile.readStringUntil('\n');
                line.trim();
                if (line.length() == 0) {
                    continue;
                }
                if (line == cleanCallsign) {
                    orderChanged = true;
                    continue;
                }
                ordered.push_back(line);
            }
            readFile.close();
        }

        if (orderChanged) {
            STORAGE_Utils::removeFile("/conversations_order.txt");
            if (!ordered.empty()) {
                VfsFile writeFile = STORAGE_Utils::openFile("/conversations_order.txt", FILE_WRITE);
                if (writeFile) {
                    for (const auto& entry : ordered) {
                        writeFile.println(entry);
                    }
                    writeFile.close();
                } else {
                    ESP_LOGW(TAG, "Failed to rewrite conversation order");
                }
            }
            changed = true;
        }

        loadUnreadState();
        bool unreadChanged = false;
        for (auto it = unreadAPRSConversations.begin(); it != unreadAPRSConversations.end();) {
            if (it->callsign == cleanCallsign) {
                it = unreadAPRSConversations.erase(it);
                unreadChanged = true;
            } else {
                ++it;
            }
        }

        if (unreadChanged) {
            saveUnreadAPRSState();
            changed = true;
        }

        if (Config.notification.ledMessage && getUnreadMessagesCount() == 0) {
            messageLed = false;
        }

        if (changed) {
            notifyUnreadChanged();
        }

        ESP_LOGI(TAG, "Deleted conversation with %s: %s",
                 cleanCallsign.c_str(), changed ? "done" : "not found");
        return changed;
    }

    bool deleteMessagesFromConversation(const String& callsign, const std::vector<int>& indices) {
        String filename = "/conversations/" + callsign + ".txt";

        if (!STORAGE_Utils::fileExists(filename)) {
            ESP_LOGW(TAG, "Conversation file not found for %s", callsign.c_str());
            return false;
        }

        std::vector<String> messages = getMessagesForContact(callsign);

        std::vector<uint8_t> removeMask(messages.size(), 0);
        int deleteCount = 0;
        for (int index : indices) {
            if (index < 0 || index >= (int)messages.size()) {
                ESP_LOGW(TAG, "Invalid message index %d for %s", index, callsign.c_str());
                continue;
            }
            if (!removeMask[index]) {
                removeMask[index] = 1;
                deleteCount++;
            }
        }

        if (deleteCount == 0) {
            return false;
        }

        std::vector<String> kept;
        kept.reserve(messages.size() - deleteCount);
        for (size_t i = 0; i < messages.size(); i++) {
            if (!removeMask[i]) {
                kept.push_back(messages[i]);
            }
        }

        if (!rewriteLinesFile(filename, kept)) {
            ESP_LOGW(TAG, "Conversation delete kept RAM state but failed to persist %s", filename.c_str());
        }

        ESP_LOGI(TAG, "Deleted %d messages from conversation with %s, %d remaining",
                 deleteCount, callsign.c_str(), kept.size());
        clampUnreadConversation(callsign);
        return true;
    }

    bool deleteMessageFromConversation(const String& callsign, int index) {
        std::vector<int> indices;
        indices.push_back(index);
        return deleteMessagesFromConversation(callsign, indices);
    }

    void saveNewMessage(uint8_t typeMessage, const String& station, const String& newMessage) {
        SharedSpiGuard spiGuard(pdMS_TO_TICKS(2000));
        if (!spiGuard.acquired()) {
            ESP_LOGW(TAG, "SPI bus busy, message not saved");
            return;
        }

        String message = newMessage;
        message.trim();

        // Check for duplicate using 30-second window
        if (isDuplicateMessage(station, message)) {
            ESP_LOGD(TAG, "Duplicate message ignored from %s", station.c_str());
            return;
        }

        if (typeMessage == 0) {   //APRS
            // Save to global messages file (backward compatibility)
            FILE* fileToAppendAPRS = STORAGE_Utils::openFile("/aprsMessages.txt", "a");
            if(!fileToAppendAPRS) {
                ESP_LOGE(TAG, "Failed to open APRS messages file for appending");
                return;
            }
            String aprsLine = station + "," + message;
            if(fprintf(fileToAppendAPRS, "%s\n", aprsLine.c_str()) < 0) {
                ESP_LOGE(TAG, "APRS message append failed");
            }
            numAPRSMessages++;
            fclose(fileToAppendAPRS);

            // Also save to per-contact conversation file
            saveToConversation(station, message, false);  // false = incoming
            incrementUnreadConversation(station);

            ESP_LOGI(TAG, "APRS msg saved to %s", STORAGE_Utils::getStorageType().c_str());
            if (Config.notification.ledMessage) {
                messageLed = true;
            }

            // Check if sender is a new contact (only for personal messages, not system messages)
            #ifdef USE_LVGL_UI
            // Skip system/service callsigns
            bool isSystemCallsign = station.startsWith("BLN") ||
                                    station.startsWith("NWS") ||
                                    station.startsWith("WX") ||
                                    station.indexOf("-15") > 0 ||  // Query services
                                    station == "WLNK-1";

            if (!isSystemCallsign && STORAGE_Utils::isSDAvailable()) {
                Contact* existingContact = STORAGE_Utils::findContact(station);
                if (existingContact == nullptr) {
                    // Unknown contact - show popup to ask user
                    ESP_LOGI(TAG, "New contact detected: %s", station.c_str());
                    LVGL_UI::showAddContactPrompt(station.c_str());
                }
            }
            #endif
        } else if (typeMessage == 1) {    //WLNK
            FILE* fileToAppendWLNK = STORAGE_Utils::openFile("/winlinkMails.txt", "a");
            if(!fileToAppendWLNK) {
                ESP_LOGE(TAG, "Failed to open Winlink mails file for appending");
                return;
            }
            String wlnkLine = station + "," + message;
            if(fprintf(fileToAppendWLNK, "%s\n", wlnkLine.c_str()) < 0) {
                ESP_LOGE(TAG, "Winlink mail append failed");
            }
            numWLNKMessages++;
            fclose(fileToAppendWLNK);
            incrementUnreadWLNK();
            ESP_LOGI(TAG, "Winlink mail saved to %s", STORAGE_Utils::getStorageType().c_str());
            if (Config.notification.ledMessage) {
                messageLed = true;
            }
        }
    }

    static bool messagePending = false;
    static bool waitingForRetryTimer = false;

    static void messageFinished() {
        lastTxTime = millis();
        if (waitingForRetryTimer) lastRetryTime = lastTxTime;
        messagePending = false;
    }

    void sendMessage(const String& station, const String& textMessage, const String& wireSuffix) {
        // wireSuffix ("}AA" reply-ack) is on air only; the conversation keeps
        // textMessage so retries with a changed AA stay one saved message.
        String newPacket = APRSPacketLib::generateMessagePacket(currentBeacon->callsign, "APLVGL", Config.path, station, textMessage + wireSuffix);
        if (textMessage.indexOf("ack") == 0 && station != "WLNK-1") {  // don't show Winlink ACK
            displayShow("<<ACK Tx>>", "", "", 500);
        } else if (station.indexOf("CA2RXU-15") == 0 && textMessage.indexOf("wrl") == 0) {
            displayShow("<WEATHER>","", "--- Sending Query ---",  1000);
            wxRequestTime = millis();
            wxRequestStatus = true;
        } else {
            displayShow((station == "WLNK-1") ? "WINLINK Tx" : " MSG Tx >", "", newPacket, 100);
        }
        waitingForRetryTimer = !wireSuffix.isEmpty();
        messagePending = LoRa_Utils::sendNewPacket(newPacket, false, messageFinished);
        if (!messagePending) messageFinished();

        // Save outgoing message to conversation file (skip ACKs)
        if (textMessage.indexOf("ack") != 0) {
            saveToConversation(station, textMessage, true);  // true = outgoing
            ESP_LOGD(TAG, "Saved outgoing message to %s", station.c_str());
        }
    }

    String getAckRequestNumber() {
        ackRequestNumber++;
        if (ackRequestNumber < 1 || ackRequestNumber > REPLY_ACK_Utils::MESSAGE_NUMBER_SLOTS) {
            ackRequestNumber = 1;
        }
        return REPLY_ACK_Utils::formatMessageNumber(ackRequestNumber);
    }

    void addToOutputBuffer(uint8_t typeOfMessage, const String& station, const String& textMessage) {
        bool alreadyInBuffer;
        if (typeOfMessage == 1) {
            alreadyInBuffer = false;
            if (!outputMessagesBuffer.empty()) {
                for (int i = 0; i < outputMessagesBuffer.size(); i++) {
                    if (outputMessagesBuffer[i].indexOf(station + "," + textMessage) == 0) {
                        alreadyInBuffer = true;
                        break;
                    }
                }
            }
            if (!outputAckRequestBuffer.empty()) {
                for (int j = 0; j < outputAckRequestBuffer.size(); j++) {
                    if (outputAckRequestBuffer[j].indexOf(station + "," + textMessage) > 1) {
                        alreadyInBuffer = true;
                        break;
                    }
                }
            }
            if (!alreadyInBuffer) {
                outputMessagesBuffer.push_back(station + "," + textMessage + "{" + getAckRequestNumber());
            }
        } else if (typeOfMessage == 0) {
            alreadyInBuffer = false;
            if (!outputMessagesBuffer.empty()) {
                for (int k = 0; k < outputMessagesBuffer.size(); k++) {
                    if (outputMessagesBuffer[k].indexOf(station + "," + textMessage) == 0) {
                        alreadyInBuffer = true;
                        break;
                    }
                }
            }
            if (!alreadyInBuffer) {
                outputMessagesBuffer.push_back(station + "," + textMessage);
            }
        }
    }

    void processOutputBuffer() {
        if (messagePending || STATION_Utils::beaconPending() || !LoRa_Utils::txAvailable()) return;
        if (!outputMessagesBuffer.empty() && (millis() - lastMsgRxTime) >= 6000 && (millis() - lastTxTime) > 3000) {
            String addressee = outputMessagesBuffer[0].substring(0, outputMessagesBuffer[0].indexOf(","));
            String message = outputMessagesBuffer[0].substring(outputMessagesBuffer[0].indexOf(",") + 1);
            if (message.indexOf("{") > 0) {     // message with ack Request
                outputAckRequestBuffer.push_back("6," + addressee + "," + message);  // 6 is for ack packets retries
                outputMessagesBuffer.erase(outputMessagesBuffer.begin());
            } else {                            // message without ack Request
                sendMessage(addressee, message);
                outputMessagesBuffer.erase(outputMessagesBuffer.begin());
                return;
            }
        }
        if (outputAckRequestBuffer.empty()) {
            ackRequestState = false;
        } else if (!outputAckRequestBuffer.empty() && (millis() - lastMsgRxTime) >= 4500 && (millis() - lastTxTime) > 3000) {
            bool sendRetry = false;
            String triesLeft = outputAckRequestBuffer[0].substring(0 , outputAckRequestBuffer[0].indexOf(","));
            switch (triesLeft.toInt()) {
                case 6:
                    sendRetry = true;
                    ackRequestState = true;
                    break;
                case 5:
                    if (millis() - lastRetryTime > 30 * 1000) sendRetry = true;
                    break;
                case 4:
                    if (millis() - lastRetryTime > 60 * 1000) sendRetry = true;
                    break;
                case 3:
                    if (millis() - lastRetryTime > 120 * 1000) sendRetry = true;
                    break;
                case 2:
                    if (millis() - lastRetryTime > 120 * 1000) sendRetry = true;
                    break;
                case 1:
                    if (millis() - lastRetryTime > 120 * 1000) sendRetry = true;
                    break;
                case 0:
                    if (millis() - lastRetryTime > 30 * 1000) {
                        ackRequestNumber = false;
                        outputAckRequestBuffer.erase(outputAckRequestBuffer.begin());
                        if (winlinkStatus > 0 && winlinkStatus < 5) {   // if not complete Winlink Challenge Process it will reset Login process
                            winlinkStatus = 0;
                        }
                    }
                    break;
            }
            if (sendRetry) {
                String rest = outputAckRequestBuffer[0].substring(outputAckRequestBuffer[0].indexOf(",") + 1);
                ackCallsignRequest = rest.substring(0, rest.indexOf(","));
                String payload = rest.substring(rest.indexOf(",") + 1);
                ackNumberRequest = payload.substring(payload.indexOf("{") + 1);                
                // Reply-ack form "{MM}AA", AA taken at each transmission.
                sendMessage(ackCallsignRequest, payload, "}" + pendingReplyAck(ackCallsignRequest));
                outputAckRequestBuffer[0] = String(triesLeft.toInt() - 1) + "," + ackCallsignRequest + "," + payload;
            }
        }
    }

    void cleanOutputAckRequestBuffer(const String& station) {
        if (!outputAckRequestBuffer.empty()) {
            for (int i = outputAckRequestBuffer.size() - 1; i >= 0; i--) {
                if (outputAckRequestBuffer[i].indexOf(station) == 0) outputAckRequestBuffer.erase(outputAckRequestBuffer.begin() + i);
            }
        }
    }

    void clean15SegBuffer() {
        if (!packet15SegBuffer.empty() && (millis() - packet15SegBuffer[0].receivedTime) >  15 * 1000) packet15SegBuffer.erase(packet15SegBuffer.begin());
    }

    bool check15SegBuffer(const String& station, const String& textMessage) {
        if (!packet15SegBuffer.empty()) {
            for (int i = 0; i < packet15SegBuffer.size(); i++) {
                if (packet15SegBuffer[i].station == station && packet15SegBuffer[i].payload == textMessage) return false;
            }
        }
        Packet15SegBuffer   packet;
        packet.receivedTime = millis();
        packet.station      = station;
        packet.payload      = textMessage;
        packet15SegBuffer.push_back(packet);
        return true;
    }
    
    void checkReceivedMessage(ReceivedLoRaPacket packet) {
        if(packet.text.isEmpty()) {
            return;
        }
        if (packet.text.substring(0,3) == "\x3c\xff\x01") {              // its an APRS packet
            //Serial.println(packet.text); // only for debug
            lastReceivedPacket = APRSPacketLib::processReceivedPacket(packet.text.substring(3),packet.rssi, packet.snr, packet.freqError);
            if (lastReceivedPacket.type == 4) {
                lastReceivedPacket.longitude = MicEUtils::normalizeDecodedLongitude(lastReceivedPacket.longitude);
            }
            if (lastReceivedPacket.sender != currentBeacon->callsign) {

                if (lastReceivedPacket.payload.indexOf("\x3c\xff\x01") != -1) {
                    lastReceivedPacket.payload = lastReceivedPacket.payload.substring(0, lastReceivedPacket.payload.indexOf("\x3c\xff\x01"));
                }

                if (check15SegBuffer(lastReceivedPacket.sender, lastReceivedPacket.payload)) {

                    // Refuse when the alias already appears in used form (ALIAS*): the
                    // library's replace is global, so a path carrying both the used and
                    // the free form would be rewritten twice, emitting "CALL**".
                    int digiColon = packet.text.indexOf(':');
                    String digiHeader = (digiColon > 0) ? packet.text.substring(0, digiColon) : packet.text;
                    bool aliasAlreadyUsed = (digiHeader.indexOf(Config.lora.digipeatAlias + "*") != -1);

                    // In test mode the main loop already handled the same packet.
                    const bool handled = Config.lora.txFormat == TrackerLacf::FORMAT && Config.lora.repeaterMode;
                    if (digipeaterActive && !handled && lastReceivedPacket.addressee != currentBeacon->callsign && !aliasAlreadyUsed) {
                        String digipeatedPacket = APRSPacketLib::generateDigipeatedPacket(packet.text, currentBeacon->callsign, Config.lora.digipeatAlias);
                        if (digipeatedPacket == "X") {
                            ESP_LOGW(TAG, "Packet won't be Repeated (Missing WIDEn-N)");
                        } else {
                            LoRa_Utils::repeatPacket(digipeatedPacket, packet, currentBeacon->callsign, 500);
                        }
                    }
                    lastHeardTracker = lastReceivedPacket.sender;

                    if (lastReceivedPacket.type == 1 && lastReceivedPacket.addressee == currentBeacon->callsign) {

                        if (ackRequestState && lastReceivedPacket.payload.indexOf("ack") == 0) {
                            if (ackCallsignRequest == lastReceivedPacket.sender && ackNumberRequest == REPLY_ACK_Utils::ackedNumber(lastReceivedPacket.payload.substring(lastReceivedPacket.payload.indexOf("ack") + 3))) {
                                outputAckRequestBuffer.erase(outputAckRequestBuffer.begin());
                                ackRequestState = false;
                                markAcked(ackCallsignRequest, ackNumberRequest);
                            }
                        }
                        if (lastReceivedPacket.payload.indexOf("{") >= 0) {
                            String replyNumber, replyAck;
                            if (REPLY_ACK_Utils::parseReplyAck(lastReceivedPacket.payload, replyNumber, replyAck)) {
                                MSG_Utils::observeReplyAck(lastReceivedPacket.sender, replyNumber);
                                // A piggybacked AA acknowledges our pending message (step 7).
                                if (ackRequestState && replyAck.length() > 0 &&
                                    ackCallsignRequest == lastReceivedPacket.sender && ackNumberRequest == replyAck &&
                                    !outputAckRequestBuffer.empty()) {
                                    outputAckRequestBuffer.erase(outputAckRequestBuffer.begin());
                                    ackRequestState = false;
                                    markAcked(ackCallsignRequest, ackNumberRequest);
                                }
                            }
                            // Exact copy of the number, "ackMM}AA" for reply-ack (step 4).
                            MSG_Utils::addToOutputBuffer(0, lastReceivedPacket.sender, "ack" + lastReceivedPacket.payload.substring(lastReceivedPacket.payload.indexOf("{") + 1));
                            lastMsgRxTime = millis();
                            lastReceivedPacket.payload = lastReceivedPacket.payload.substring(0, lastReceivedPacket.payload.indexOf("{"));
                        }

                        if (Config.notification.buzzerActive && Config.notification.messageRxBeep) NOTIFICATION_Utils::messageBeep();
                        
                        if (lastReceivedPacket.payload.indexOf("ping") == 0 || lastReceivedPacket.payload.indexOf("Ping") == 0 || lastReceivedPacket.payload.indexOf("PING") == 0) {
                            lastMsgRxTime = millis();
                            MSG_Utils::addToOutputBuffer(0, lastReceivedPacket.sender, "pong, 73!");
                        }

                        if (lastReceivedPacket.sender == "CA2RXU-15" && lastReceivedPacket.payload.indexOf("WX") == 0) {    // WX = WeatherReport
                            ESP_LOGI(TAG, "Weather Report Received");
                            const String& wxCleaning     = lastReceivedPacket.payload.substring(lastReceivedPacket.payload.indexOf("WX ") + 3);
                            const String& place          = wxCleaning.substring(0,wxCleaning.indexOf(","));
                            const String& placeCleaning  = wxCleaning.substring(wxCleaning.indexOf(",")+1);
                            const String& summary        = placeCleaning.substring(0,placeCleaning.indexOf(","));
                            const String& sumCleaning    = placeCleaning.substring(placeCleaning.indexOf(",")+2);
                            const String& temperature    = sumCleaning.substring(0,sumCleaning.indexOf("P"));
                            const String& tempCleaning   = sumCleaning.substring(sumCleaning.indexOf("P")+1);
                            const String& pressure       = tempCleaning.substring(0,tempCleaning.indexOf("H"));
                            const String& presCleaning   = tempCleaning.substring(tempCleaning.indexOf("H")+1);
                            const String& humidity       = presCleaning.substring(0,presCleaning.indexOf("W"));
                            const String& humCleaning    = presCleaning.substring(presCleaning.indexOf("W")+1);
                            const String& windSpeed      = humCleaning.substring(0,humCleaning.indexOf(","));
                            const String& windCleaning   = humCleaning.substring(humCleaning.indexOf(",")+1);
                            const String& windDegrees    = windCleaning.substring(windCleaning.indexOf(",")+1,windCleaning.indexOf("\n"));

                            String fifthLineWR = temperature;
                            fifthLineWR += "C  ";
                            fifthLineWR += pressure;
                            fifthLineWR += "hPa  ";
                            fifthLineWR += humidity;
                            fifthLineWR += "%";

                            String sixthLineWR = "(wind ";
                            sixthLineWR += windSpeed;
                            sixthLineWR += "m/s ";
                            sixthLineWR += windDegrees;
                            sixthLineWR += "deg)";

                            displayShow("<WEATHER>", "From --> " + lastReceivedPacket.sender, place, summary, fifthLineWR, sixthLineWR);
                            menuDisplay = 300;
                            menuTime = millis();
                        } else if (lastReceivedPacket.sender == "WLNK-1") {
                            if (winlinkStatus == 0 && !Config.simplifiedTrackerMode) {
                                lastMsgRxTime = millis();
                                if (lastReceivedPacket.payload.indexOf("ack") != 0) {
                                    saveNewMessage(0, lastReceivedPacket.sender, lastReceivedPacket.payload);
                                }                                    
                            } else if (winlinkStatus == 1 && ackNumberRequest == REPLY_ACK_Utils::ackedNumber(lastReceivedPacket.payload.substring(lastReceivedPacket.payload.indexOf("ack") + 3))) {
                                ESP_LOGD(TAG, "---> Waiting Challenge");
                                lastMsgRxTime = millis();
                                winlinkStatus = 2;
                                menuDisplay = 500;
                            } else if ((winlinkStatus >= 1 || winlinkStatus <= 3) &&lastReceivedPacket.payload.indexOf("Login [") == 0) {
                                WINLINK_Utils::processWinlinkChallenge(lastReceivedPacket.payload.substring(lastReceivedPacket.payload.indexOf("[")+1,lastReceivedPacket.payload.indexOf("]")));
                                ESP_LOGI(TAG, "---> Challenge Received/Processed/Sent");
                                lastMsgRxTime = millis();
                                winlinkStatus = 3;
                                menuDisplay = 501;
                            } else if (winlinkStatus == 3 && ackNumberRequest == REPLY_ACK_Utils::ackedNumber(lastReceivedPacket.payload.substring(lastReceivedPacket.payload.indexOf("ack") + 3))) {
                                ESP_LOGD(TAG, "---> Challenge Ack Received");
                                lastMsgRxTime = millis();
                                winlinkStatus = 4;
                                menuDisplay = 502;
                            } else if (lastReceivedPacket.payload.indexOf("Login valid for") > 0) {
                                ESP_LOGI(TAG, "---> Login Successful");
                                lastMsgRxTime = millis();
                                winlinkStatus = 5;
                                displayShow(" WINLINK>", "", " LOGGED !!!!", 2000);
                                cleanOutputAckRequestBuffer("WLNK-1");
                                menuDisplay = 5000;
                            } else if (winlinkStatus == 5 && lastReceivedPacket.payload.indexOf("Log off successful") == 0 ) {
                                ESP_LOGI(TAG, "---> Log Out");
                                lastMsgRxTime = millis();
                                displayShow(" WINLINK>", "", "    LOG OUT !!!", 2000);
                                cleanOutputAckRequestBuffer("WLNK-1");
                                lastChallengeTime = 0;
                                winlinkStatus = 0;
                            } else if ((winlinkStatus == 5) && (lastReceivedPacket.payload.indexOf("Log off successful") == -1) && (lastReceivedPacket.payload.indexOf("Login valid") == -1) && (lastReceivedPacket.payload.indexOf("Login [") == -1) && (lastReceivedPacket.payload.indexOf("ack") == -1)) {
                                lastMsgRxTime = millis();
                                #ifdef USE_LVGL_UI
                                    LVGL_UI::showMessage("WLNK-1", lastReceivedPacket.payload.c_str());
                                #else
                                    displayShow("<WLNK Rx >", "", lastReceivedPacket.payload, 3000);
                                #endif
                                saveNewMessage(1, lastReceivedPacket.sender, lastReceivedPacket.payload);
                            } 
                        } else {
                            if (!Config.simplifiedTrackerMode) {
                                lastMsgRxTime = millis();

                                #ifdef USE_LVGL_UI
                                    LVGL_UI::showMessage(lastReceivedPacket.sender.c_str(), lastReceivedPacket.payload.c_str());
                                #elif defined(HAS_TFT)
                                    displayShow("< MSG Rx >", "From --> " + lastReceivedPacket.sender, lastReceivedPacket.payload , 3000);
                                #else
                                    displayShow("< MSG Rx >", "From --> " + lastReceivedPacket.sender, lastReceivedPacket.payload , "", "", "", 3000);
                                #endif

                                if (lastReceivedPacket.payload.indexOf("ack") != 0) {
                                    saveNewMessage(0, lastReceivedPacket.sender, lastReceivedPacket.payload);
                                }
                            }
                        }
                    } else {
                        if ((lastReceivedPacket.type == 0 || lastReceivedPacket.type == 4) && !Config.simplifiedTrackerMode) {
                            GPS_Utils::calculateDistanceCourse(lastReceivedPacket.sender, lastReceivedPacket.latitude, lastReceivedPacket.longitude);
                            // Store station for map display
                            // Combine overlay (table: / or \) + symbol (char) for correct APRS symbol format
                            String fullSymbol = lastReceivedPacket.overlay + lastReceivedPacket.symbol;
                            STATION_Utils::addMapStation(lastReceivedPacket.sender, lastReceivedPacket.latitude, lastReceivedPacket.longitude,
                                                         fullSymbol, lastReceivedPacket.overlay, lastReceivedPacket.rssi);
                        }
                        if (Config.notification.buzzerActive && Config.notification.stationBeep && !digipeaterActive) {
                            NOTIFICATION_Utils::stationHeardBeep();
                        }
                    }
                }
            }
        }   
    }

}
