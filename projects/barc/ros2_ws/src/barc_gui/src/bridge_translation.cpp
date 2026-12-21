// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The Bridge's translation cache and its requests to the translator. Part of
// the class declared in bridge.hpp.

#include "barc_gui/bridge.hpp"

#include <mutex>
#include <string>
#include <vector>

namespace barc_gui
{

QString Bridge::text(const QString & original)
{
  if (original.isEmpty()) {
    return original;
  }
  std::lock_guard<std::mutex> lock(translation_mutex_);
  auto it = translations_.find({original, language_});
  if (it != translations_.end()) {
    return it->second;
  }
  to_translate_.insert(original);
  return original;
}

void Bridge::setLanguage(Language language)
{
  std::lock_guard<std::mutex> lock(translation_mutex_);
  language_ = language;
}

void Bridge::flushTranslations()
{
  std::vector<std::string> batch;
  Language language;
  {
    std::lock_guard<std::mutex> lock(translation_mutex_);
    if (translating_ || to_translate_.empty()) {
      return;
    }
    if (!cli_translate_->service_is_ready()) {
      // Without a translator there is nothing to wait for. The phrases are
      // dropped instead of piling up: if the node shows up later, the next
      // paint asks for them again by itself.
      to_translate_.clear();
      return;
    }
    language = language_;
    for (const auto & phrase : to_translate_) {
      batch.push_back(phrase.toStdString());
    }
    to_translate_.clear();
    translating_ = true;
  }

  auto req = std::make_shared<barc_interfaces::srv::Translate::Request>();
  req->texts = batch;
  req->language = (language == Language::EN) ? "en" : "es";

  cli_translate_->async_send_request(
    req,
    [this, batch, language](
      rclcpp::Client<barc_interfaces::srv::Translate>::SharedFuture future) {
      auto response = future.get();
      {
        std::lock_guard<std::mutex> lock(translation_mutex_);
        translating_ = false;
        // The translator returns as many phrases as it was given. If they do
        // not match, the whole batch is dropped: pairing a misaligned list by
        // position would put each translation on the phrase next to it.
        if (!response || response->texts.size() != batch.size()) {
          return;
        }
        for (size_t i = 0; i < batch.size(); ++i) {
          translations_[{QString::fromStdString(batch[i]), language}] =
          QString::fromStdString(response->texts[i]);
        }
      }
      emit translationsReady();
    });
}

}  // namespace barc_gui
