#include "LemLog/logger/Sink.hpp"

#include "pros/rtos.hpp"

#include <algorithm>
#include <utility>

namespace logger {
namespace {

std::list<Sink*>& registeredSinks() {
    static std::list<Sink*> sinks;
    return sinks;
}

pros::Mutex& sinkMutex() {
    static pros::Mutex mutex;
    return mutex;
}

} // namespace

Sink::Sink(std::string name) : m_name(std::move(name)) {
    sinkMutex().take();
    registeredSinks().push_back(this);
    sinkMutex().give();
}

Sink::~Sink() {
    sinkMutex().take();
    registeredSinks().remove(this);
    sinkMutex().give();
}

void Sink::addToAllowList(const std::string& topic) {
    if (std::find(m_allowList.begin(), m_allowList.end(), topic) == m_allowList.end()) {
        m_allowList.push_back(topic);
    }
}

void Sink::removeFromAllowList(const std::string& topic) {
    m_allowList.remove(topic);
}

void Sink::addToBlockedList(const std::string& topic) {
    if (std::find(m_blockedList.begin(), m_blockedList.end(), topic) == m_blockedList.end()) {
        m_blockedList.push_back(topic);
    }
}

void Sink::removeFromBlockedList(const std::string& topic) {
    m_blockedList.remove(topic);
}

void Sink::setLoggingLevel(Level level) {
    m_minLevel = level;
}

const std::string& Sink::getName() const& {
    return m_name;
}

SinkStatus Sink::send(Level level, const std::string& topic,
                      const std::string& message) {
    if (static_cast<int>(level) < static_cast<int>(m_minLevel) ||
        std::find(m_blockedList.begin(), m_blockedList.end(), topic) != m_blockedList.end() ||
        (!m_allowList.empty() &&
         std::find(m_allowList.begin(), m_allowList.end(), topic) == m_allowList.end())) {
        return SinkStatus::OK;
    }
    return write(level, topic, message);
}

void log(Level level, const std::string& topic, const std::string& message) {
    pros::Mutex& mutex = sinkMutex();
    mutex.take();
    auto& sinks = registeredSinks();
    for (auto current = sinks.begin(); current != sinks.end();) {
        const SinkStatus status = (*current)->send(level, topic, message);
        if (status == SinkStatus::ERROR) {
            current = sinks.erase(current);
        } else {
            ++current;
        }
    }
    mutex.give();
}

} // namespace logger
