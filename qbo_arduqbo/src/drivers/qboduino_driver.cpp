/*
 * Software License Agreement (GPLv2 License)
 *
 * Copyright (c) 2012 Thecorpora, Inc.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License as
 * published by the Free Software Foundation; either version 2 of
 * the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston,
 * MA 02110-1301, USA.
 *
 * Authors: Miguel Angel Julian <miguel.a.j@openqbo.org>;
 *
 */

#include <chrono>
#include <unistd.h>
#include <algorithm>
#include <limits>
#include "qbo_arduqbo/drivers/head_frame.hpp"
#include "qbo_arduqbo/drivers/qboduino_driver.h"

QboDuinoDriver::QboDuinoDriver(std::string port1, int baud1, std::string port2, int baud2, float timeout1, float timeout2)
  : firstDevice(), secondDevice(), timeout1_(timeout1 * 1000), timeout2_(timeout2 * 1000)
{
    bool any_detected = false;

    if (!port1.empty()) {
        try {
            firstDevice.open(port1.c_str(), baud1);
        } catch (...) {}

        usleep(5500000);  // Boot Arduino

        if (!firstDevice.portOpen()) {
            std::cout << "Unable to open " << port1 << " port" << std::endl;
        } else {
            int board_id = -1, version = -1;
            boards_["first"] = &firstDevice;
            timeouts_["first"] = &timeout1_;
            int code = getVersion("first", board_id, version);
            if (code >= 0 && board_id == 0 && !boards_.count("base")) {
                boards_["base"] = &firstDevice;
                timeouts_["base"] = &timeout1_;
                any_detected = true;
            } else if (code >= 0 && qboHead::supported(board_id, version) && !boards_.count("head")) {
                head_version_ = version;
                boards_["head"] = &firstDevice;
                timeouts_["head"] = &timeout1_;
                any_detected = true;
            } else {
                std::cout << "Not QBO Board detected at " << port1 << std::endl;
            }
        }
    } else {
        std::cout << "[INFO] No port1 specified — skipping port 1\n";
    }

    if (!port2.empty()) {
        try {
            secondDevice.open(port2.c_str(), baud2);
        } catch (...) {}

        usleep(5500000);  // Boot Arduino

        if (!secondDevice.portOpen()) {
            std::cout << "Unable to open " << port2 << " port" << std::endl;
        } else {
            int board_id = -1, version = -1;
            boards_["second"] = &secondDevice;
            timeouts_["second"] = &timeout2_;
            int code = getVersion("second", board_id, version);
            if (code >= 0 && board_id == 0 && !boards_.count("base")) {
                boards_["base"] = &secondDevice;
                timeouts_["base"] = &timeout2_;
                std::cout << "Base control board fount at " << port2 << " and inicialiced at " << baud2 << " baudrate" << std::endl;
                any_detected = true;
            } else if (code >= 0 && qboHead::supported(board_id, version) && !boards_.count("head")) {
                head_version_ = version;
                boards_["head"] = &secondDevice;
                timeouts_["head"] = &timeout2_;
                std::cout << "Head control board fount at " << port2 << " and inicialiced at " << baud2 << " baudrate" << std::endl;
                any_detected = true;
            } else {
                std::cout << "Not QBO Board detected at " << port2 << std::endl;
            }
        }
    } else {
        std::cout << "[INFO] No port2 specified — skipping port 2\n";
    }

    if (!any_detected) {
        std::cerr << "❌ No Q.bo board detected on any port. Aborting.\n";
        exit(-1);
    }
}


int QboDuinoDriver::read(cereal::CerealPort *ser, std::string &lectura, long timeout)
{
    std::string buf;

    try
    {
        if (!ser->readBetween(&buf, static_cast<char>(INPUT_FLAG), static_cast<char>(OUTPUT_FLAG), timeout))
        {
            return -1;
        }
    }
    catch (...)
    {
        return -1;
    }

    int code = processResponse((uint8_t *)buf.c_str(), buf.size(), lectura);
    switch (code)
    {
    case 1:
        break;
    case -1:
        lectura.clear();
        break;
    case -2:
        lectura.clear();
        break;
    case -3:
        lectura.clear();
        break;
    case -4:
        lectura.clear();
        break;
    default:
        lectura.clear();
        break;
    }
    return code;
}

int QboDuinoDriver::write(cereal::CerealPort *ser, std::string &escritura)
{
    std::string serialData;
    prepareData(escritura, serialData);
    return ser->write(serialData.c_str(), serialData.size());
}

int QboDuinoDriver::processResponse(uint8_t *buf, uint32_t length, std::string &lectura)
{
    lectura.clear();
    if (length < 5 || length > 257)
        return -1;
    if (buf[0] != INPUT_FLAG)
        return -2;
    if (buf[length - 1] != OUTPUT_FLAG)
        return -3;
    uint8_t data[128];
    bool escapeEntrada = false;
    int datosComando = 0;
    for (uint32_t i = 1; i < length - 1; i++)
    {
        if (datosComando >= static_cast<int>(sizeof(data))) return -1;
        if (escapeEntrada)
        {
            data[datosComando] = buf[i] + 2;
            escapeEntrada = false;
            datosComando++;
        }
        else if (buf[i] == INPUT_SCAPE)
            escapeEntrada = true;
        else
        {
            data[datosComando] = buf[i];
            escapeEntrada = false;
            datosComando++;
        }
    }
    if (escapeEntrada || datosComando < 3 || datosComando != data[1] + 3) return -1;
    uint8_t check = pearson(data, datosComando - 1);
    uint8_t inCheck = data[datosComando - 1];

    if (check != inCheck)
    {
        return -4;
    }
    for (int i = 0; i < datosComando - 1; i++)
        lectura.push_back(data[i]);
    return 1;
}

void QboDuinoDriver::prepareData(std::string &escritura, std::string &preparedData)
{
    preparedData.clear();
    preparedData.push_back(INPUT_FLAG);

    uint8_t check = pearson((uint8_t *)escritura.c_str(), (uint8_t)escritura.size());
    escritura.push_back((char)check);

    for (unsigned int i = 0; i < escritura.size(); i++)
    {
        if ((uint8_t)escritura[i] == INPUT_FLAG || (uint8_t)escritura[i] == INPUT_SCAPE || (uint8_t)escritura[i] == OUTPUT_FLAG)
        {
            preparedData.push_back(INPUT_SCAPE);
            preparedData.push_back(escritura[i] - 2);
        }
        else
        {
            preparedData.push_back(escritura[i]);
        }
    }

    preparedData.push_back(OUTPUT_FLAG);
}

int QboDuinoDriver::lockAndSendComand(std::string board, CComando &comand, std::vector<dataUnion> &response, std::vector<dataUnion> &data)
{
    response.clear();
    if (!boards_.count(board)) return -2;
    if (board!="base" && board!="head") return -2;
    auto &mutex = board=="head" ? sending_data_head_mutex_ : sending_data_mutex_;
    const long timeout = *timeouts_.at(board);
    // Head V3 requests must not spend seconds waiting behind another callback.
    const long wait_ms = board=="head" && qboHead::digital(head_version_)
        ? qboHead::DIGITAL_TIMEOUT_MS : std::max(1L,timeout)+100;
    std::unique_lock<std::timed_mutex> lock(mutex,std::defer_lock);
    if (!lock.try_lock_for(std::chrono::milliseconds(wait_ms))) return -3;
    if (board=="head") head_cache_.invalidate();
    return sendComand(board,comand,response,data);
}

int QboDuinoDriver::readHead(cereal::CerealPort *ser, std::string &decoded, long timeout)
{
    decoded.clear();
    const auto deadline=qboHead::Clock::now()+std::chrono::milliseconds(std::max(1L,std::min(timeout,10000L)));
    qboHead::FrameReader reader;
    while(qboHead::Clock::now()<deadline) {
        const auto left=std::chrono::duration_cast<std::chrono::milliseconds>(deadline-qboHead::Clock::now()).count();
        if (left<=0) break;
        char byte=0;
        if (ser->read(&byte,1,static_cast<int>(left))!=1) continue;
        auto result=reader.push(static_cast<uint8_t>(byte));
        if (result==qboHead::FrameResult::Overflow) return -6;
        if (result==qboHead::FrameResult::Complete)
            return qboHead::decodeFrame(reader.data(),reader.size(),decoded,pearson);
    }
    return -6;
}

int QboDuinoDriver::sendComand(std::string board, CComando &comand, std::vector<dataUnion> &response, std::vector<dataUnion> &data)
{
    response.clear();
    if (!boards_.count(board) || !timeouts_.count(board)) return -2;
    auto *ser=boards_.at(board);
    long timeout=*timeouts_.at(board);
    std::string request;
    if (comand.serialize(data,request)<0) return -4;
    const bool head=board=="head";
    const bool probing=board=="first" || board=="second";
    const uint8_t cmd=static_cast<uint8_t>(request[0]);
    if (head && qboHead::digital(head_version_)) timeout=std::min(timeout,long(qboHead::DIGITAL_TIMEOUT_MS));
    if (head && head_version_==qboHead::LEGACY && (cmd==0x54 || cmd==0x55))
        timeout=std::max(timeout,4000L); // original tests block for up to 3.2 s
    try {
        ser->flush();
        if (write(ser,request)<=0) return -5;
        std::string reply;
        int rc=(head || probing) ? readHead(ser,reply,timeout) : read(ser,reply,timeout);
        if (rc!=1) return rc==qboHead::NACK ? rc : -6;
        // V2 firmware declared a one-byte uninitialized TEST_NOSE reply.
        // Accept it as legacy ACK only, never interpret the byte as feedback.
        if (head && head_version_==qboHead::LEGACY && cmd==0x55 &&
            reply.size()==3 && uint8_t(reply[0])==cmd && uint8_t(reply[1])==1) return 1;
        if (comand.deserialize(reply,response)<0) return -7;
        return 1;
    } catch (...) { return -6; }
}

int QboDuinoDriver::getVersion(std::string board, int &board_number, int &version)
{
    CComando command=comandosSet_.version;
    std::vector<dataUnion> data,sent;
    int code=(board=="base" || board=="head") ?
        lockAndSendComand(board,command,data,sent) : sendComand(board,command,data,sent);
    if (code<0) return code;
    if (data.size()!=2) return -7;
    const int id=data[0].b, ver=data[1].b;
    if (board=="head" && (!qboHead::supported(id,ver) || ver!=head_version_)) return qboHead::UNSUPPORTED;
    if (board=="base" && id!=0) return -7;
    board_number=id; version=ver;
    return code;
}

int QboDuinoDriver::setSpeed(float linear, float angular)
{
    dataUnion d;
    std::vector<dataUnion> data, resp;
    d.f = linear;
    data.push_back(d);
    d.f = angular;
    data.push_back(d);
    CComando comand = comandosSet_.setSpeed;
    return (lockAndSendComand("base", comand, resp, data));
}

int QboDuinoDriver::getOdometry(float &x, float &y, float &th)
{
    std::vector<dataUnion> data, sent;
    CComando comand = comandosSet_.getOdometry;
    int code = lockAndSendComand("base", comand, data, sent);
    if (code < 0)
        return code;
    x = data[0].f;
    y = data[1].f;
    th = data[2].f;
    return code;
}

int QboDuinoDriver::setOdometry(float x, float y, float th)
{
    std::vector<dataUnion> input(3), output;

    input[0].f = x;
    input[1].f = y;
    input[2].f = th;

    CComando comand = comandosSet_.setOdometry;
    return lockAndSendComand("base", comand, output, input);
}

int QboDuinoDriver::setMouth(uint8_t b0, uint8_t b1, uint8_t b2)
{
    if (qboHead::digital(head_version_) && (b2 & 15)) return qboHead::INVALID_ARGUMENT;
    dataUnion d;
    std::vector<dataUnion> data, resp;
    d.b = b0;
    data.push_back(d);
    d.b = b1;
    data.push_back(d);
    d.b = b2;
    data.push_back(d);

    CComando comand = comandosSet_.mouth;
    return (lockAndSendComand("head", comand, resp, data));
}

int QboDuinoDriver::testMouth()
{
    std::vector<dataUnion> data, sent;

    CComando comand = comandosSet_.testMouth;
    int code = lockAndSendComand("head", comand, data, sent);
    return code;
}

int QboDuinoDriver::setNose(uint8_t nose)
{
    if (nose>7) return qboHead::INVALID_ARGUMENT;
    dataUnion d;
    std::vector<dataUnion> data, resp;
    d.b = nose;
    data.push_back(d);

    CComando comand = comandosSet_.nose;
    int code = lockAndSendComand("head", comand, resp, data);
    return code;
}

int QboDuinoDriver::testNose()
{
    std::vector<dataUnion> data, sent;

    CComando comand = comandosSet_.testNose;
    int code = lockAndSendComand("head", comand, data, sent);
    return code;
}

int QboDuinoDriver::setMouthAnimation(bool enable)
{
    std::vector<dataUnion> data, sent;

    dataUnion param;
    param.b = static_cast<uint8_t>(enable);
    sent.push_back(param);

    CComando comand = comandosSet_.setMouthAnimation;
    return lockAndSendComand("head", comand, data, sent);
}

int QboDuinoDriver::setMouthLevel(uint8_t level)
{
    if (!qboHead::digital(head_version_)) return qboHead::UNSUPPORTED;
    if (level>4) return qboHead::INVALID_ARGUMENT;
    std::vector<dataUnion> sent(1), response;
    sent[0].b=level;
    CComando command=comandosSet_.setMouthLevel;
    return lockAndSendComand("head",command,response,sent);
}

int QboDuinoDriver::readHeadStatus(qboHead::Sample &sample)
{
    if (!qboHead::digital(head_version_)) return qboHead::UNSUPPORTED;
    std::unique_lock<std::timed_mutex> lock(sending_data_head_mutex_,std::try_to_lock);
    if (!lock.owns_lock()) return -3; // telemetry must not queue behind animation
    head_cache_.invalidate();
    CComando command=comandosSet_.getHeadStatus;
    std::vector<dataUnion> data,sent;
    int rc=sendComand("head",command,data,sent);
    if (rc<0) return rc;
    if (data.size()!=qboHead::SIZE) return qboHead::INVALID_STATUS;
    std::array<uint8_t,qboHead::SIZE> raw{};
    for (size_t i=0;i<raw.size();++i) raw[i]=data[i].b;
    qboHead::Status status;
    if (!qboHead::decode(raw.data(),raw.size(),status)) return qboHead::INVALID_STATUS;
    const auto now=qboHead::Clock::now();
    head_cache_.store(status,now);
    sample={status,now};
    return 1;
}

bool QboDuinoDriver::cachedHeadStatus(qboHead::Sample &sample,std::chrono::milliseconds max_age) const
{
    return head_cache_.get(sample,max_age,qboHead::Clock::now());
}

int QboDuinoDriver::setLCD(std::string msg)
{
    dataUnion d;
    std::vector<dataUnion> data, resp;
    d.s = msg;
    data.push_back(d);

    CComando comand = comandosSet_.lcd;
    return (lockAndSendComand("base", comand, resp, data));
}

int QboDuinoDriver::getBattery(float &level, uint8_t &stat)
{
    std::vector<dataUnion> data, sent;

    CComando comand = comandosSet_.getBattery;
    int code = lockAndSendComand("base", comand, data, sent);
    if (code < 0)
        return code;
    // Reject malformed responses before accessing the payload.
    if (data.size() != 2)
        return -1;

    // QBoard1 reports a QBoard3 communication failure with FF FF.
    if (static_cast<uint8_t>(data[0].b) == 0xFF &&
        static_cast<uint8_t>(data[1].b) == 0xFF)
        return -1;

    level = static_cast<float>(data[0].b);
    stat = static_cast<uint8_t>(data[1].b);
    return code;
}

int QboDuinoDriver::getMicReport(int16_t &ambient_noise, uint8_t &sound_direction, uint16_t &m0, uint16_t &m1, uint16_t &m2)
{
    std::vector<dataUnion> data, sent;

    if (qboHead::digital(head_version_)) return qboHead::UNSUPPORTED;
    CComando command = comandosSet_.getMicReport;
    int code = lockAndSendComand("head", command, data, sent);
    if (code < 0) return code;
    if (data.size()!=5) return -7;

    ambient_noise   = data[0].h;
    sound_direction = data[1].b;
    m0 = data[2].h;
    m1 = data[3].h;
    m2 = data[4].h;

    return code;
}

int QboDuinoDriver::setAutoupdateSensors(std::map<uint8_t, uint8_t> sensors)
{
    dataUnion d;
    std::vector<dataUnion> data, resp;
    std::map<uint8_t, uint8_t>::iterator it;
    for (it = sensors.begin(); it != sensors.end(); ++it)
    {
        uint8_t addr  = it->first;
        uint8_t group = it->second;

        d.b = addr;
        data.push_back(d);
        d.b = group;
        data.push_back(d);
    }

    CComando comand = comandosSet_.setAutoupdateSrfs;
    return lockAndSendComand("base", comand, resp, data);
}

int QboDuinoDriver::getSensorSnapshot(std::array<uint8_t, qboSnapshot::SIZE> &snapshot)
{
    CComando command(qboSnapshot::COMMAND, 0, qboSnapshot::SIZE, "", "b");
    std::vector<dataUnion> data, sent;
    if (!boards_.count("base")) return -2;
    std::unique_lock<std::timed_mutex> lock(sending_data_mutex_, std::try_to_lock);
    if (!lock.owns_lock()) return -3; // telemetry must not queue behind motor traffic
    auto *ser = boards_.at("base");
    try {
        std::string request;
        if (command.serialize(sent, request) < 0) return -4;
        ser->flush();
        if (write(ser, request) <= 0) return -5;
        const auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(100);
        std::array<uint8_t,100> raw{};
        uint32_t length=0;
        bool complete=false;
        while (std::chrono::steady_clock::now()<deadline) {
            const auto left=std::chrono::duration_cast<std::chrono::milliseconds>(
                deadline-std::chrono::steady_clock::now()).count();
            if (left<=0) break;
            char byte=0;
            if (ser->read(&byte,1,static_cast<int>(left))!=1) continue;
            const auto v=static_cast<uint8_t>(byte);
            if (v==INPUT_FLAG) { length=0; raw[length++]=v; continue; }
            if (!length) continue;
            if (length>=raw.size()) return -6;
            raw[length++]=v;
            if (v==OUTPUT_FLAG) { complete=true; break; }
        }
        std::string decoded;
        if (!complete || processResponse(raw.data(),length,decoded)!=1 ||
            command.deserialize(decoded,data)<0) return -6;
    } catch (...) { return -6; }
    if (data.size() != snapshot.size()) return -7;
    std::array<uint8_t, qboSnapshot::SIZE> candidate{};
    for (size_t i=0; i<candidate.size(); ++i) candidate[i]=data[i].b;
    if (!qboSnapshot::validPacket(candidate.data(), candidate.size())) return -7;
    snapshot=candidate;
    return 1;
}

int QboDuinoDriver::getDistanceSensors(std::map<uint8_t, unsigned short> &sensorsDistances)
{
    dataUnion d;
    std::vector<dataUnion> data, sent;
    sensorsDistances.clear();

    CComando comand = comandosSet_.getAllSensors;
    int code = lockAndSendComand("base", comand, data, sent);
    if (code < 0)
        return code;
    for (unsigned int i = 0; i < data.size() / 2; i++)
    {
        sensorsDistances[data[2 * i].b] = data[2 * i + 1].h;
    }
    return code;
}

int QboDuinoDriver::setParametersSensors(const std::map<uint8_t, float> &minAlertDistances)
{
    CComando command = comandosSet_.setParametersSensors;

    std::vector<dataUnion> req, resp;

    for (const auto &kv : minAlertDistances)
    {
        uint8_t addr = kv.first;
        float minDist = kv.second;

        dataUnion d;
        d.b = addr;
        req.push_back(d);

        dataUnion d2;
        uint8_t minDistRaw = static_cast<uint8_t>(minDist * 100.0f + 0.5f);
        d2.b = minDistRaw;
        req.push_back(d2);
    }

    int ret = lockAndSendComand("base", command, resp, req);
    if (ret < 0)
        return ret;

    return 0;
}

int QboDuinoDriver::getAdcReads(std::vector<uint8_t> addreses, std::vector<unsigned int> &readedValues)
{
    dataUnion d;
    std::vector<dataUnion> recived, sent;
    readedValues.clear();
    if (addreses.size() == 0)
        return 1;
    for (size_t i = 0; i < addreses.size(); i++)
    {
        d.b = addreses[i];
        sent.push_back(d);
    }

    CComando comand = comandosSet_.adcReads;
    int code = lockAndSendComand("base", comand, recived, sent);
    if (code < 0)
        return code;
    for (unsigned int i = 0; i < recived.size(); i++)
    {
        readedValues.push_back(recived[i].h);
    }
    return code;
}

int QboDuinoDriver::getIMU(int16_t &gyroX, int16_t &gyroY, int16_t &gyroZ, int16_t &accelerometerX, int16_t &accelerometerY, int16_t &accelerometerZ)
{
    std::vector<dataUnion> data, sent;

    CComando comand = comandosSet_.getIMU;
    int code = lockAndSendComand("base", comand, data, sent);
    if (code < 0)
        return code;
    // GET_IMU returns six signed 16-bit values (hhhhhh).
    if (data.size() != 6)
        return -1;

    gyroX = static_cast<int16_t>(data[0].h);
    gyroY = static_cast<int16_t>(data[1].h);
    gyroZ = static_cast<int16_t>(data[2].h);
    accelerometerX = static_cast<int16_t>(data[3].h);
    accelerometerY = static_cast<int16_t>(data[4].h);
    accelerometerZ = static_cast<int16_t>(data[5].h);
    return code;
}

int QboDuinoDriver::calibrateIMU(uint8_t &result)
{
    std::vector<dataUnion> data, sent;

    CComando comand = comandosSet_.calibrateIMU;
    int code = lockAndSendComand("base", comand, data, sent);
    if (code < 0)
        return code;

    result = data[0].b;
    return code;
}

int QboDuinoDriver::resetStall()
{
    std::vector<dataUnion> data, sent;

    CComando comand = comandosSet_.resetStall;
    int code = lockAndSendComand("base", comand, data, sent);
    printf("command (code: %d)\n", code);
    return code;
}

int QboDuinoDriver::getMotorsState(uint8_t &state)
{
    std::vector<dataUnion> data, sent;

    CComando comand = comandosSet_.getMotorsState;
    int code = lockAndSendComand("base", comand, data, sent);
    if (code < 0)
        return code;
    state = (uint8_t)data[0].b;
    return code;
}

int QboDuinoDriver::getInfraRed(uint8_t &ir0, uint8_t &ir1, uint8_t &ir2)
{
    std::vector<dataUnion> data, sent;

    CComando comand = comandosSet_.getInfraRed;
    int code = lockAndSendComand("base", comand, data, sent);
    if (code < 0)
        return code;
    ir0 = (uint16_t)data[0].b;
    ir1 = (uint16_t)data[1].b;
    ir2 = (uint16_t)data[2].b;
    return code;
}

int QboDuinoDriver::getI2cDevicesState(uint8_t &state)
{
    std::vector<dataUnion> data, sent;

    CComando comand = comandosSet_.getI2cState;
    int code = lockAndSendComand("base", comand, data, sent);
    if (code < 0)
        return code;
    state = (uint16_t)data[0].b;
    return code;
}

uint8_t pearson(uint8_t *key, uint8_t len)
{
    uint8_t hash = 0;
    for (uint8_t i = 0; i < len; i++)
    {
        hash = pearsondata[hash ^ key[i]];
    }
    return (hash);
}


