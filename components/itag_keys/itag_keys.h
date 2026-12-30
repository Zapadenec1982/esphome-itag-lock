#pragma once
#ifdef USE_ESP32
#include <atomic>
#include <string>
#include <vector>
#include "esphome/components/esp32_ble_client/ble_client_base.h"
#include "esphome/components/esp32_ble_tracker/esp32_ble_tracker.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/time/real_time_clock.h"
#include "esphome/components/web_server_base/web_server_base.h"
#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"

namespace esphome::itag_keys {

namespace espbt = esphome::esp32_ble_tracker;
class ItagKeys;

/// One BLE connection. Follows the address the hub asks for.
class ItagSlot : public esp32_ble_client::BLEClientBase {
 public:
  void set_hub(ItagKeys *hub) { this->hub_ = hub; }
  void want(uint64_t mac) { this->wanted_ = mac; }
  uint64_t wanted() const { return this->wanted_; }
  void reconcile();
  bool ready() { return this->ready_ && this->connected(); }
  int battery() const { return this->battery_; }
  bool gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                           esp_ble_gattc_cb_param_t *param) override;

 protected:
  void after_connect_();
  ItagKeys *hub_{nullptr};
  uint64_t wanted_{0};
  uint16_t h_button_{0}, h_beep_{0}, h_batt_{0};
  std::atomic<int> battery_{-1};
  std::atomic<bool> ready_{false};
};

struct Key {
  uint64_t mac;
  char name[41];
};

struct Found {
  uint64_t mac;
  int rssi;
  uint32_t seen;
};

struct Presence {
  uint64_t mac;
  uint32_t seen;
};

class ItagKeys : public Component, public espbt::ESPBTDeviceListener, public AsyncWebHandler {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::AFTER_BLUETOOTH; }

  void set_web_base(web_server_base::WebServerBase *b) { this->web_ = b; }
  void set_time(time::RealTimeClock *t) { this->time_ = t; }
  void set_max_keys(size_t n) { this->max_keys_ = n; }
  void add_slot(ItagSlot *s) {
    s->set_hub(this);
    this->slots_.push_back(s);
  }
  void set_first_key(uint64_t mac, const char *name) {
    this->first_mac_ = mac;
    this->first_name_ = name;
  }
  void set_last_open_sensor(text_sensor::TextSensor *s) { this->last_[0] = s; }
  void set_last_presence_sensor(text_sensor::TextSensor *s) { this->last_[1] = s; }
  void set_last_event_sensor(text_sensor::TextSensor *s) { this->last_[2] = s; }
  void set_nearby_sensor(text_sensor::TextSensor *s) { this->nearby_ = s; }
  void set_found_sensor(text_sensor::TextSensor *s) { this->found_sensor_ = s; }

  // Management from Home Assistant (main loop).
  void start_search();
  void add_nearest(const std::string &name);
  void delete_by_name(const std::string &name);

  Trigger<> *get_open_trigger() { return &this->open_trigger_; }

  /// Called by a slot when its tag button is pressed (main loop).
  void on_press(uint64_t mac);
  /// Called when the relay turns on; journals openings that did not come from here.
  void relay_on();
  /// Opens from the wired exit button (main loop).
  void open_exit() { this->open_("відкрито кнопкою виходу", "", 0); }

  bool parse_device(const espbt::ESPBTDevice &device) override;
  bool canHandle(AsyncWebServerRequest *request) const override;
  void handleRequest(AsyncWebServerRequest *request) override;

 protected:
  void open_(const char *who, const std::string &name, uint64_t mac);
  void load_();
  /// Adds, deletes or renames a key. Returns an HTTP status and sets msg.
  int change_(const std::string &op, uint64_t mac, const std::string &name, const char *&msg);
  void watch_();
  void claim_slot_(uint64_t mac);  // lock_ held
  bool save_();  // lock_ held
  void journal_(const char *event, const std::string &who, uint64_t mac);
  void flush_journal_();
  void append_(int log, const std::vector<std::string> &lines);  // file_lock_ held
  void split_old_journal_();
  void send_state_(AsyncWebServerRequest *request);
  void send_file_(AsyncWebServerRequest *request);
  void send_tail_(AsyncWebServerRequest *request);
  void send_json_(AsyncWebServerRequest *request);
  std::string tail_(int log);
  int find_(uint64_t mac) const;  // lock_ held

  web_server_base::WebServerBase *web_{nullptr};
  time::RealTimeClock *time_{nullptr};
  std::vector<ItagSlot *> slots_;
  size_t max_keys_{10};
  Trigger<> open_trigger_;
  uint64_t first_mac_{0};
  const char *first_name_{nullptr};

  Mutex lock_;  // keys_, found_
  std::vector<Key> keys_;
  std::vector<Found> found_;
  std::atomic<uint32_t> learn_until_{0};
  std::atomic<bool> learning_{false};
  std::atomic<bool> web_open_{false};

  text_sensor::TextSensor *last_[3]{};  // openings, presence, events
  text_sensor::TextSensor *nearby_{nullptr};
  text_sensor::TextSensor *found_sensor_{nullptr};
  std::vector<Presence> present_;  // main loop only
  uint32_t last_watch_{0};

  Mutex queue_lock_;  // queue_
  std::vector<std::string> queue_;
  Mutex file_lock_;  // journal files
  bool fs_ok_{false};
  uint32_t last_open_{0};
  bool own_open_{false};
};

}  // namespace esphome::itag_keys
#endif
