#include "itag_keys.h"
#ifdef USE_ESP32
#include <algorithm>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <sys/stat.h>
#include <unistd.h>
#include <esp_spiffs.h>
#include <nvs.h>
#include "esphome/core/log.h"

extern const uint8_t ITAG_KEYS_HTML[];
extern const size_t ITAG_KEYS_HTML_LEN;

namespace esphome::itag_keys {

static const char *const TAG = "itag_keys";
struct Log {
  const char *id;
  const char *file;
  const char *old;
  long max;  // rotated at this size; both files of every log together stay under 80 KB of the 128 KB partition
};
static constexpr Log LOGS[3] = {
    {"open", "/journal/open.csv", "/journal/open0.csv", 20 * 1024},
    {"presence", "/journal/pres.csv", "/journal/pres0.csv", 14 * 1024},
    {"event", "/journal/event.csv", "/journal/event0.csv", 6 * 1024},
};
static constexpr int LOG_COUNT = 3;

// Which log a "time;event;who;mac" line belongs to.
static int log_of(const std::string &line) {
  const std::string event = line.substr(line.find(';') + 1);
  if (event.rfind("відкрито", 0) == 0)
    return 0;
  if (event.rfind("з'явився", 0) == 0 || event.rfind("пішов", 0) == 0)
    return 1;
  return 2;
}

static int log_by_id(const std::string &id) {
  for (int i = 0; i < LOG_COUNT; i++) {
    if (id == LOGS[i].id)
      return i;
  }
  return 0;
}

static constexpr uint32_t LEARN_MS = 60000;
static constexpr uint32_t GONE_MS = 60000;  // a tag counts as gone after this long without a link

static std::string mac_str(uint64_t m) {
  char b[18];
  snprintf(b, sizeof b, "%02X:%02X:%02X:%02X:%02X:%02X", (unsigned) (m >> 40) & 0xFF, (unsigned) (m >> 32) & 0xFF,
           (unsigned) (m >> 24) & 0xFF, (unsigned) (m >> 16) & 0xFF, (unsigned) (m >> 8) & 0xFF, (unsigned) m & 0xFF);
  return b;
}

static uint64_t mac_parse(const std::string &s) {
  unsigned v[6];
  char extra;
  if (s.size() != 17 || sscanf(s.c_str(), "%2x:%2x:%2x:%2x:%2x:%2x%c", v, v + 1, v + 2, v + 3, v + 4, v + 5, &extra) != 6)
    return 0;
  uint64_t m = 0;
  for (unsigned x : v)
    m = (m << 8) | x;
  return m;
}

// Drops characters that would break the CSV or JSON, then cuts to max bytes on a UTF-8 boundary.
static std::string clean_name(const std::string &in, size_t max) {
  std::string out;
  for (char c : in) {
    if ((uint8_t) c >= 0x20 && c != 0x7F && c != ';' && c != '"' && c != '\\')
      out += c;
  }
  while (!out.empty() && (out[0] == ' ' || out[0] == '=' || out[0] == '+' || out[0] == '-' || out[0] == '@'))
    out.erase(0, 1);
  if (out.size() > max) {
    size_t n = max;
    while (n > 0 && ((uint8_t) out[n] & 0xC0) == 0x80)
      n--;
    out.resize(n);
  }
  while (!out.empty() && out.back() == ' ')
    out.pop_back();
  return out;
}

// ---------- ItagSlot ----------

void ItagSlot::reconcile() {
  if (this->address_ == this->wanted_)
    return;
  auto st = this->state();
  if (st == espbt::ClientState::IDLE) {
    this->battery_ = -1;
    this->set_address(this->wanted_);
    this->set_auto_connect(this->wanted_ != 0);
  } else if (st != espbt::ClientState::INIT && st != espbt::ClientState::DISCONNECTING && !this->disconnect_pending()) {
    this->set_auto_connect(false);
    this->disconnect();
  }
}

bool ItagSlot::gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                                   esp_ble_gattc_cb_param_t *param) {
  if (!BLEClientBase::gattc_event_handler(event, gattc_if, param))
    return false;
  switch (event) {
    case ESP_GATTC_SEARCH_CMPL_EVT: {
      this->ready_ = false;
      auto *button = this->get_characteristic(0xFFE0, 0xFFE1);
      if (button == nullptr) {
        ESP_LOGW(TAG, "%s: no FFE0/FFE1, not an iTag", this->address_str());
        this->h_button_ = 0;
        this->disconnect();
        break;
      }
      this->h_button_ = button->handle;
      auto *beep = this->get_characteristic(0xFFE0, 0xFFE2);
      this->h_beep_ = beep ? beep->handle : 0;
      auto *batt = this->get_characteristic(0x180F, 0x2A19);
      this->h_batt_ = batt ? batt->handle : 0;
      auto err = this->register_for_notify(this->h_button_);
      if (err != ESP_OK) {
        ESP_LOGW(TAG, "%s: register_for_notify failed: %d", this->address_str(), err);
        this->disconnect();
      }
      break;
    }
    case ESP_GATTC_REG_FOR_NOTIFY_EVT:
      if (param->reg_for_notify.handle != this->h_button_)
        break;
      if (param->reg_for_notify.status != ESP_GATT_OK) {
        ESP_LOGW(TAG, "%s: notify registration status %d", this->address_str(), param->reg_for_notify.status);
        this->disconnect();
        break;
      }
      this->ready_ = true;
      ESP_LOGI(TAG, "%s: ready", this->address_str());
      this->set_timeout("after", 2000, [this]() { this->after_connect_(); });
      break;
    case ESP_GATTC_NOTIFY_EVT:
      if (param->notify.handle == this->h_button_ && param->notify.value_len > 0 && this->address_ == this->wanted_)
        this->hub_->on_press(this->address_);
      break;
    case ESP_GATTC_WRITE_CHAR_EVT:
      if (param->write.handle == this->h_beep_) {
        ESP_LOGI(TAG, "%s: beep off, status %d", this->address_str(), param->write.status);
        if (this->h_batt_ != 0)
          esp_ble_gattc_read_char(this->gattc_if_, this->conn_id_, this->h_batt_, ESP_GATT_AUTH_REQ_NONE);
      }
      break;
    case ESP_GATTC_READ_CHAR_EVT:
      if (param->read.handle == this->h_batt_ && param->read.status == ESP_GATT_OK && param->read.value_len > 0)
        this->battery_ = param->read.value[0];
      break;
    case ESP_GATTC_DISCONNECT_EVT:
    case ESP_GATTC_CLOSE_EVT:
      this->ready_ = false;
      break;
    default:
      break;
  }
  return true;
}

void ItagSlot::after_connect_() {
  if (!this->ready())
    return;
  if (this->h_beep_ != 0) {
    uint8_t off = 0;
    esp_ble_gattc_write_char(this->gattc_if_, this->conn_id_, this->h_beep_, 1, &off, ESP_GATT_WRITE_TYPE_RSP,
                             ESP_GATT_AUTH_REQ_NONE);
  } else if (this->h_batt_ != 0) {
    esp_ble_gattc_read_char(this->gattc_if_, this->conn_id_, this->h_batt_, ESP_GATT_AUTH_REQ_NONE);
  }
}

// ---------- ItagKeys ----------

// Rotation needs stat(), rename() and remove(); checks them on a scratch file.
static bool files_work() {
  const char *a = "/journal/t0", *b = "/journal/t1";
  remove(a);
  remove(b);
  FILE *f = fopen(a, "w");
  if (f == nullptr)
    return false;
  fputs("test", f);
  fclose(f);
  struct stat st;
  bool ok = stat(a, &st) == 0 && st.st_size == 4 && rename(a, b) == 0 && stat(a, &st) != 0 && stat(b, &st) == 0;
  ok = remove(b) == 0 && ok;
  ESP_LOGI(TAG, "Journal file check: %s", ok ? "ok" : "FAILED");
  return ok;
}

void ItagKeys::setup() {
  esp_vfs_spiffs_conf_t conf = {
      .base_path = "/journal", .partition_label = "journal", .max_files = 4, .format_if_mount_failed = true};
  esp_err_t err = esp_vfs_spiffs_register(&conf);
  this->fs_ok_ = err == ESP_OK;
  if (!this->fs_ok_)
    ESP_LOGE(TAG, "Journal storage failed: %s", esp_err_to_name(err));
  if (this->fs_ok_ && !files_work())
    ESP_LOGE(TAG, "Journal files cannot be renamed or removed");
  this->split_old_journal_();
  this->load_();
  this->journal_("запуск", "", 0);
  this->web_->init();
  this->web_->add_handler(this);
}

void ItagKeys::dump_config() {
  ESP_LOGCONFIG(TAG, "iTag keys: %u of %u, journal %s", (unsigned) this->keys_.size(), (unsigned) this->max_keys_,
                this->fs_ok_ ? "ok" : "FAILED");
}

void ItagKeys::load_() {
  nvs_handle_t h;
  esp_err_t err = nvs_open("itag_keys", NVS_READONLY, &h);
  bool stored = false;
  if (err == ESP_OK) {
    size_t len = 0;
    err = nvs_get_blob(h, "keys", nullptr, &len);
    if (err == ESP_OK && len % sizeof(Key) == 0) {
      stored = true;
      this->keys_.resize(len / sizeof(Key));
      if (len > 0 && nvs_get_blob(h, "keys", this->keys_.data(), &len) != ESP_OK)
        this->keys_.clear();
      for (auto &k : this->keys_)
        k.name[sizeof(k.name) - 1] = 0;
    }
    uint8_t empty = 0;
    if (nvs_get_u8(h, "empty", &empty) == ESP_OK && empty)
      stored = true;
    nvs_close(h);
  }
  if (this->keys_.size() > this->max_keys_)
    this->keys_.resize(this->max_keys_);
  // Only a missing list gets the first key; a list the owner emptied stays empty.
  if (!stored && err == ESP_ERR_NVS_NOT_FOUND && this->first_mac_ != 0) {
    Key k{};
    k.mac = this->first_mac_;
    snprintf(k.name, sizeof k.name, "%s", clean_name(this->first_name_, sizeof(k.name) - 1).c_str());
    this->keys_.push_back(k);
    this->save_();
  }
}

bool ItagKeys::save_() {
  nvs_handle_t h;
  if (nvs_open("itag_keys", NVS_READWRITE, &h) != ESP_OK)
    return false;
  esp_err_t err;
  if (this->keys_.empty()) {
    err = nvs_set_u8(h, "empty", 1);
    if (err == ESP_OK) {
      err = nvs_erase_key(h, "keys");
      if (err == ESP_ERR_NVS_NOT_FOUND)
        err = ESP_OK;
    }
  } else {
    err = nvs_set_blob(h, "keys", this->keys_.data(), this->keys_.size() * sizeof(Key));
  }
  if (err == ESP_OK)
    err = nvs_commit(h);
  nvs_close(h);
  if (err != ESP_OK)
    ESP_LOGE(TAG, "Saving keys failed: %s", esp_err_to_name(err));
  return err == ESP_OK;
}

int ItagKeys::find_(uint64_t mac) const {
  for (size_t i = 0; i < this->keys_.size(); i++) {
    if (this->keys_[i].mac == mac)
      return i;
  }
  return -1;
}

void ItagKeys::loop() {
  {
    LockGuard g(this->lock_);
    for (auto *s : this->slots_) {
      if (s->wanted() != 0 && this->find_(s->wanted()) < 0)
        s->want(0);  // the key was deleted
    }
  }
  for (auto *s : this->slots_)
    s->reconcile();
  if (this->learning_ && (int32_t) (millis() - this->learn_until_) >= 0)
    this->learning_ = false;
  if (this->web_open_.exchange(false))
    this->open_("відкрито з веб", "", 0);
  this->watch_();
  this->flush_journal_();
}

void ItagKeys::open_(const char *event, const std::string &name, uint64_t mac) {
  this->journal_(event, name, mac);
  this->own_open_ = true;
  this->open_trigger_.trigger();
  this->own_open_ = false;
}

void ItagKeys::relay_on() {
  if (!this->own_open_)
    this->journal_("відкрито з Home Assistant", "", 0);
}

void ItagKeys::on_press(uint64_t mac) {
  std::string name;
  {
    LockGuard g(this->lock_);
    int i = this->find_(mac);
    if (i < 0)
      return;  // deleted while still connected
    name = this->keys_[i].name;
  }
  ESP_LOGI(TAG, "Button: %s", mac_str(mac).c_str());
  this->open_("відкрито брелоком", name, mac);
}

// Gives a tag that was just heard a connection slot: its own, a free one, or one whose tag is away.
void ItagKeys::claim_slot_(uint64_t mac) {
  ItagSlot *pick = nullptr;
  for (auto *s : this->slots_) {
    if (s->wanted() == mac)
      return;
    if (s->state() != espbt::ClientState::IDLE)
      continue;
    if (s->wanted() == 0) {
      if (pick == nullptr || pick->wanted() != 0)
        pick = s;
    } else if (pick == nullptr) {
      pick = s;
    }
  }
  if (pick != nullptr)
    pick->want(mac);
}

bool ItagKeys::parse_device(const espbt::ESPBTDevice &device) {
  {
    LockGuard g(this->lock_);
    if (this->find_(device.address_uint64()) >= 0) {
      this->claim_slot_(device.address_uint64());
      return false;
    }
  }
  if (!this->learning_)
    return false;
  bool itag = false;
  auto name = device.get_name();
  if (name.size() >= 4 && strncasecmp(name.c_str(), "itag", 4) == 0)
    itag = true;
  for (auto &u : device.get_service_uuids()) {
    if (u == espbt::ESPBTUUID::from_uint16(0xFFE0))
      itag = true;
  }
  if (!itag)
    return false;
  uint64_t mac = device.address_uint64();
  LockGuard g(this->lock_);
  if (this->find_(mac) >= 0)
    return false;
  for (auto &f : this->found_) {
    if (f.mac == mac) {
      f.rssi = device.get_rssi();
      f.seen = millis();
      return false;
    }
  }
  if (this->found_.size() < 10)
    this->found_.push_back({mac, device.get_rssi(), millis()});
  return false;
}

// ---------- journal ----------

void ItagKeys::journal_(const char *event, const std::string &who, uint64_t mac) {
  char when[ESPTime::STRFTIME_BUFFER_SIZE];
  auto now = this->time_->now();
  if (now.is_valid())
    now.strftime(when, sizeof when, "%Y-%m-%d %H:%M:%S");
  else
    snprintf(when, sizeof when, "без часу +%" PRIu32 " с", millis() / 1000);
  std::string line = std::string(when) + ";" + event + ";" + who + ";" + (mac ? mac_str(mac) : "") + "\n";
  LockGuard g(this->queue_lock_);
  if (this->queue_.size() < 50)
    this->queue_.push_back(std::move(line));
}

void ItagKeys::flush_journal_() {
  std::vector<std::string> lines;
  {
    LockGuard g(this->queue_lock_);
    if (this->queue_.empty())
      return;
    lines.swap(this->queue_);
  }
  std::vector<std::string> split[LOG_COUNT];
  for (auto &l : lines)
    split[log_of(l)].push_back(std::move(l));
  for (int i = 0; i < LOG_COUNT; i++) {
    if (split[i].empty())
      continue;
    if (this->last_[i] != nullptr) {
      // "date time;event;who;mac" becomes "date time event: who"
      const std::string &l = split[i].back();
      const size_t a = l.find(';'), b = l.find(';', a + 1), c = l.find(';', b + 1);
      std::string t = l.substr(0, a) + " " + l.substr(a + 1, b - a - 1);
      if (c > b + 1)
        t += ": " + l.substr(b + 1, c - b - 1);
      this->last_[i]->publish_state(t);
    }
    if (this->fs_ok_) {
      LockGuard g(this->file_lock_);
      this->append_(i, split[i]);
    }
  }
}

void ItagKeys::append_(int log, const std::vector<std::string> &lines) {
  const Log &l = LOGS[log];
  struct stat st;
  if (stat(l.file, &st) == 0 && st.st_size > l.max) {
    remove(l.old);
    if (rename(l.file, l.old) != 0)
      remove(l.file);  // losing old lines is better than a full partition
  }
  FILE *f = fopen(l.file, "a");
  if (f == nullptr) {
    ESP_LOGE(TAG, "Cannot open the journal");
    return;
  }
  bool ok = true;
  for (auto &line : lines)
    ok &= fputs(line.c_str(), f) >= 0;
  if (fclose(f) != 0 || !ok)
    ESP_LOGE(TAG, "Journal write failed");
}

// Earlier firmware kept everything in one file and copied it to the separate logs at every start.
// Rebuilds each log as the old lines once, then the lines that only the separate log has.
void ItagKeys::split_old_journal_() {
  static const char *const ONE = "/journal/journal.csv";
  static const char *const TMP = "/journal/tmp.csv";
  struct stat st;
  if (!this->fs_ok_ || stat(ONE, &st) != 0)
    return;
  LockGuard g(this->file_lock_);
  char buf[256];
  for (int i = 0; i < LOG_COUNT; i++) {
    std::vector<std::string> old;
    FILE *in = fopen(ONE, "r");
    FILE *out = fopen(TMP, "w");
    if (in == nullptr || out == nullptr) {
      if (in != nullptr)
        fclose(in);
      if (out != nullptr)
        fclose(out);
      return;
    }
    while (fgets(buf, sizeof buf, in) != nullptr) {
      std::string line = buf;
      if (line.back() == '\n' && std::count(line.begin(), line.end(), ';') == 3 && log_of(line) == i) {
        fputs(buf, out);
        old.push_back(std::move(line));
      }
    }
    fclose(in);
    in = fopen(LOGS[i].file, "r");
    if (in != nullptr) {
      while (fgets(buf, sizeof buf, in) != nullptr) {
        if (std::find(old.begin(), old.end(), buf) == old.end())
          fputs(buf, out);
      }
      fclose(in);
    }
    if (fclose(out) != 0)
      return;
    remove(LOGS[i].file);
    rename(TMP, LOGS[i].file);
  }
  remove(ONE);
}

int ItagKeys::change_(const std::string &op, uint64_t mac, const std::string &name, const char *&msg) {
  int code = 200;
  const char *event = nullptr;
  msg = "ok";
  std::string who = name;
  {
    LockGuard g(this->lock_);
    const auto backup = this->keys_;
    const int i = this->find_(mac);
    if (op == "add") {
      if (i >= 0) {
        code = 409;
        msg = "Цей брелок уже додано";
      } else if (this->keys_.size() >= this->max_keys_) {
        code = 409;
        msg = "Немає вільного місця, видали старий брелок";
      } else {
        Key k{};
        k.mac = mac;
        snprintf(k.name, sizeof k.name, "%s", name.c_str());
        this->keys_.push_back(k);
        event = "додано";
      }
    } else if (i < 0) {
      code = 404;
      msg = "Такого брелока немає";
    } else if (op == "delete") {
      who = this->keys_[i].name;
      this->keys_.erase(this->keys_.begin() + i);
      event = "видалено";
    } else {
      memset(this->keys_[i].name, 0, sizeof(Key::name));
      snprintf(this->keys_[i].name, sizeof(Key::name), "%s", name.c_str());
      event = "перейменовано";
    }
    if (event != nullptr && !this->save_()) {
      this->keys_ = backup;
      event = nullptr;
      code = 500;
      msg = "Не вдалося записати в пам'ять";
    }
    if (event != nullptr) {
      this->found_.erase(std::remove_if(this->found_.begin(), this->found_.end(),
                                        [mac](const Found &f) { return f.mac == mac; }),
                         this->found_.end());
    }
  }
  if (event != nullptr)
    this->journal_(event, who, mac);
  return code;
}

// ---------- Home Assistant ----------

void ItagKeys::start_search() {
  {
    LockGuard g(this->lock_);
    this->found_.clear();
  }
  this->learn_until_ = millis() + LEARN_MS;
  this->learning_ = true;
}

void ItagKeys::add_nearest(const std::string &raw) {
  const std::string name = clean_name(raw, sizeof(Key::name) - 1);
  uint64_t mac = 0;
  int best = -70;  // weaker tags are not at the lock
  {
    LockGuard g(this->lock_);
    for (auto &f : this->found_) {
      if (millis() - f.seen < 20000 && f.rssi > best) {
        best = f.rssi;
        mac = f.mac;
      }
    }
  }
  const char *msg = "ok";
  if (name.empty()) {
    msg = "Вкажи назву брелока";
  } else if (mac == 0) {
    msg = "Нового брелока поруч немає, натисни пошук";
  } else if (this->change_("add", mac, name, msg) == 200) {
    return;
  }
  if (this->last_[2] != nullptr)
    this->last_[2]->publish_state(std::string("Помилка: ") + msg);
}

void ItagKeys::delete_by_name(const std::string &raw) {
  const std::string name = clean_name(raw, sizeof(Key::name) - 1);
  uint64_t mac = 0;
  int count = 0;
  {
    LockGuard g(this->lock_);
    for (auto &k : this->keys_) {
      if (name == k.name) {
        mac = k.mac;
        count++;
      }
    }
  }
  const char *msg = "ok";
  if (count == 0) {
    msg = "Брелока з такою назвою немає";
  } else if (count > 1) {
    msg = "Кілька брелоків з такою назвою, видали на сторінці замка";
  } else if (this->change_("delete", mac, "", msg) == 200) {
    return;
  }
  if (this->last_[2] != nullptr)
    this->last_[2]->publish_state(std::string("Помилка: ") + msg);
}

// Journals who came near and who left, once a second.
void ItagKeys::watch_() {
  if (millis() - this->last_watch_ < 1000)
    return;
  this->last_watch_ = millis();
  std::vector<Key> keys;
  std::string found;
  {
    LockGuard g(this->lock_);
    keys = this->keys_;
    for (auto &f : this->found_) {
      if (this->learning_ && millis() - f.seen < 20000 && found.size() < 200)
        found += (found.empty() ? "" : ", ") + mac_str(f.mac);
    }
  }
  this->present_.erase(std::remove_if(this->present_.begin(), this->present_.end(),
                                      [&keys](const Presence &p) {
                                        return std::none_of(keys.begin(), keys.end(),
                                                            [&p](const Key &k) { return k.mac == p.mac; });
                                      }),
                       this->present_.end());
  std::string near;
  for (auto &k : keys) {
    bool online = false;
    for (auto *s : this->slots_) {
      if (s->wanted() == k.mac && s->ready())
        online = true;
    }
    auto p = std::find_if(this->present_.begin(), this->present_.end(),
                          [&k](const Presence &x) { return x.mac == k.mac; });
    if (online) {
      if (p == this->present_.end()) {
        this->present_.push_back({k.mac, millis()});
        this->journal_("з'явився поруч", k.name, k.mac);
      } else {
        p->seen = millis();
      }
    } else if (p != this->present_.end()) {
      if (millis() - p->seen < GONE_MS) {
        online = true;  // short radio gap
      } else {
        this->present_.erase(p);
        this->journal_("пішов", k.name, k.mac);
      }
    }
    if (online && near.size() < 200)
      near += (near.empty() ? "" : ", ") + std::string(k.name);
  }
  if (near.empty())
    near = "нікого";
  if (this->nearby_ != nullptr && (!this->nearby_->has_state() || this->nearby_->state != near))
    this->nearby_->publish_state(near);
  if (found.empty())
    found = this->learning_ ? "шукаю" : "пошук вимкнено";
  if (this->found_sensor_ != nullptr && (!this->found_sensor_->has_state() || this->found_sensor_->state != found))
    this->found_sensor_->publish_state(found);
}

// ---------- web ----------

bool ItagKeys::canHandle(AsyncWebServerRequest *request) const {
  char buf[AsyncWebServerRequest::URL_BUF_SIZE];
  auto url = request->url_to(buf);
  return url == "/" || url == "/journal.csv" || strncmp(url.c_str(), "/api/", 5) == 0;
}

void ItagKeys::send_state_(AsyncWebServerRequest *request) {
  std::string j = "{\"max\":" + std::to_string(this->max_keys_);
  char when[ESPTime::STRFTIME_BUFFER_SIZE] = "";
  auto now = this->time_->now();
  if (now.is_valid())
    now.strftime(when, sizeof when, "%Y-%m-%d %H:%M:%S");
  j += ",\"time\":\"" + std::string(when) + "\",\"journal\":" + (this->fs_ok_ ? "true" : "false");
  int32_t left = this->learning_ ? (int32_t) (this->learn_until_ - millis()) / 1000 : 0;
  j += ",\"learn\":" + std::to_string(std::max<int32_t>(left, 0)) + ",\"keys\":[";
  {
    LockGuard g(this->lock_);
    bool first = true;
    for (auto &k : this->keys_) {
      bool online = false;
      int batt = -1;
      for (auto *s : this->slots_) {
        if (s->wanted() == k.mac) {
          online = s->ready();
          batt = s->battery();
        }
      }
      j += std::string(first ? "" : ",") + "{\"mac\":\"" + mac_str(k.mac) + "\",\"name\":\"" + k.name +
           "\",\"online\":" + (online ? "true" : "false") + ",\"battery\":" + std::to_string(batt) + "}";
      first = false;
    }
    j += "],\"found\":[";
    first = true;
    for (auto &f : this->found_) {
      if (millis() - f.seen > 20000)
        continue;
      j += std::string(first ? "" : ",") + "{\"mac\":\"" + mac_str(f.mac) + "\",\"rssi\":" + std::to_string(f.rssi) + "}";
      first = false;
    }
  }
  j += "]}";
  auto *r = request->beginResponse(200, "application/json", j);
  r->addHeader("Cache-Control", "no-store");
  request->send(r);
}

void ItagKeys::send_file_(AsyncWebServerRequest *request) {
  const Log &log = LOGS[log_by_id(request->arg("log"))];
  const std::string disposition = std::string("attachment; filename=\"itag-") + log.id + ".csv\"";
  httpd_req_t *req = *request;
  httpd_resp_set_type(req, "text/csv; charset=utf-8");
  httpd_resp_set_hdr(req, "Content-Disposition", disposition.c_str());
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  const char *head = "\xEF\xBB\xBFчас;подія;хто;MAC\n";
  if (httpd_resp_send_chunk(req, head, strlen(head)) != ESP_OK)
    return;
  std::vector<char> buf(1024);
  for (const char *path : {log.old, log.file}) {
    long pos = 0;
    while (this->fs_ok_) {
      size_t n = 0;
      {
        LockGuard g(this->file_lock_);  // not held while the client downloads
        FILE *f = fopen(path, "r");
        if (f == nullptr)
          break;
        if (fseek(f, pos, SEEK_SET) == 0)
          n = fread(buf.data(), 1, buf.size(), f);
        fclose(f);
      }
      if (n == 0)
        break;
      pos += n;
      if (httpd_resp_send_chunk(req, buf.data(), n) != ESP_OK)
        return;
    }
  }
  httpd_resp_send_chunk(req, nullptr, 0);
}

std::string ItagKeys::tail_(int log) {
  std::string out;
  if (!this->fs_ok_)
    return out;
  LockGuard g(this->file_lock_);
  for (const char *path : {LOGS[log].file, LOGS[log].old}) {  // the old file only fills up a short tail
    if (out.size() >= 1024)
      break;
    FILE *f = fopen(path, "r");
    if (f == nullptr)
      continue;
    fseek(f, 0, SEEK_END);
    long size = ftell(f), from = std::max(0L, size - 4096);
    fseek(f, from, SEEK_SET);
    std::string part(size - from, 0);
    part.resize(fread(part.data(), 1, part.size(), f));
    fclose(f);
    if (from > 0)
      part.erase(0, part.find('\n') + 1);
    out.insert(0, part);
  }
  return out;
}

void ItagKeys::send_tail_(AsyncWebServerRequest *request) {
  auto *r = request->beginResponse(200, "text/plain; charset=utf-8", this->tail_(log_by_id(request->arg("log"))));
  r->addHeader("Cache-Control", "no-store");
  request->send(r);
}

// The last 15 lines of every log, newest first, for the Home Assistant REST integration.
void ItagKeys::send_json_(AsyncWebServerRequest *request) {
  std::string j = "{";
  for (int i = 0; i < LOG_COUNT; i++) {
    const std::string text = this->tail_(i);
    j += std::string(i ? "," : "") + "\"" + LOGS[i].id + "\":[";
    size_t end = text.size();
    for (int n = 0; n < 15 && end > 0; n++) {
      const size_t nl = end >= 2 ? text.rfind('\n', end - 2) : std::string::npos;
      const size_t start = nl == std::string::npos ? 0 : nl + 1;
      const std::string l = text.substr(start, end - 1 - start);
      end = start;
      const size_t a = l.find(';'), b = l.find(';', a + 1), c = l.find(';', b + 1);
      if (a == std::string::npos || b == std::string::npos || c == std::string::npos)
        continue;
      j += std::string(j.back() == '[' ? "" : ",") + "{\"time\":\"" + l.substr(0, a) + "\",\"event\":\"" +
           l.substr(a + 1, b - a - 1) + "\",\"who\":\"" + l.substr(b + 1, c - b - 1) + "\"}";
    }
    j += "]";
  }
  j += "}";
  auto *r = request->beginResponse(200, "application/json", j);
  r->addHeader("Cache-Control", "no-store");
  request->send(r);
}

void ItagKeys::handleRequest(AsyncWebServerRequest *request) {
  std::string url;
  {
    char buf[AsyncWebServerRequest::URL_BUF_SIZE];
    url = request->url_to(buf).c_str();
  }
  const bool post = request->method() == HTTP_POST;
  const char *text = "text/plain; charset=utf-8";

  if (!post) {
    if (url == "/") {
      request->send(request->beginResponse(200, "text/html; charset=utf-8", ITAG_KEYS_HTML, ITAG_KEYS_HTML_LEN));
    } else if (url == "/api/state") {
      this->send_state_(request);
    } else if (url == "/api/journal.json") {
      this->send_json_(request);
    } else if (url == "/api/journal") {
      this->send_tail_(request);
    } else if (url == "/journal.csv") {
      this->send_file_(request);
    } else {
      request->send(404);
    }
    return;
  }

  if (url == "/api/open") {
    this->web_open_ = true;
    request->send(200, text, "ok");
    return;
  }
  if (url == "/api/learn") {
    this->start_search();
    request->send(200, text, "ok");
    return;
  }

  const uint64_t mac = mac_parse(request->arg("mac"));
  const std::string name = clean_name(request->arg("name"), sizeof(Key::name) - 1);
  if (url != "/api/add" && url != "/api/delete" && url != "/api/rename") {
    request->send(404);
    return;
  }
  if (mac == 0) {
    request->send(400, text, "Невірний MAC");
    return;
  }
  if (url != "/api/delete" && name.empty()) {
    request->send(400, text, "Вкажи назву брелока");
    return;
  }

  const char *msg;
  const int code = this->change_(url.substr(5), mac, name, msg);
  request->send(code, text, msg);
}

}  // namespace esphome::itag_keys
#endif
