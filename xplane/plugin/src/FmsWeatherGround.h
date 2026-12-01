#pragma once

#include "Traffic.h"
#include "Udp.h"
#include <string>

namespace Meridian {

Json FmsPlan();
void AnswerMetar(const std::string& icao, Udp& udp, const sockaddr_in& to);
void HandleFmsLoad(const FmsLoad& req, Udp& udp, const sockaddr_in& to);
void HandleWeatherAt(const WeatherQuery& query, Udp& udp, const sockaddr_in& to);
void HandleGroundOp(const GroundOp& op, Udp& udp, const sockaddr_in& to);

} // namespace Meridian
