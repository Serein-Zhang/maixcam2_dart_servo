#include "../imu/sample.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace dual_imu;
static void expect(bool ok){if(!ok)throw std::runtime_error("IMU decode regression");}
static std::vector<uint8_t> icm_frame(int16_t ax,int16_t ay,int16_t az,int16_t gx,int16_t gy,int16_t gz) {
    std::vector<uint8_t> data{0,0};
    for(int16_t value:{ax,ay,az,gx,gy,gz}) {
        const auto bits=static_cast<uint16_t>(value);
        data.push_back(static_cast<uint8_t>(bits>>8));
        data.push_back(static_cast<uint8_t>(bits));
    }
    return data;
}
static std::vector<uint8_t> bmi_frame(int16_t ax,int16_t ay,int16_t az,int16_t gx,int16_t gy,int16_t gz) {
    std::vector<uint8_t> data;
    for(int16_t value:{ax,ay,az,gx,gy,gz}) {
        const auto bits=static_cast<uint16_t>(value);
        data.push_back(static_cast<uint8_t>(bits));
        data.push_back(static_cast<uint8_t>(bits>>8));
    }
    data.insert(data.end(),{0x56,0x34,0x12});
    return data;
}
int main() {
    // Independent little/big-endian wire fixtures; accel sensitivity is 2048 LSB/g at +/-16g.
    auto icm=decode_icm(icm_frame(2048,-2048,4096,131,-131,0));
    expect(icm.values[0]==1 && icm.values[1]==-1 && icm.values[2]==2);
    expect(std::abs(icm.values[3]-2.0)<1e-9 && std::abs(icm.values[4]+2.0)<1e-9 && icm.temperature==25 && icm.valid);
    auto bmi=decode_bmi(bmi_frame(2048,-2048,4096,131,-131,0),{0,4});
    expect(bmi.values[0]==1 && bmi.values[1]==-1 && bmi.values[2]==2);
    expect(std::abs(bmi.values[3]-131.0/65.536)<1e-9 && std::abs(bmi.values[4]+131.0/65.536)<1e-9);
    expect(bmi.sensor_time==0x123456 && bmi.temperature==25 && bmi.valid);

    // Exact full-scale endpoints, one-count-inside values, and legacy +/-4g scaling.
    auto icm_limits=decode_icm(icm_frame(32767,-32768,32766,32767,-32768,32766));
    auto bmi_limits=decode_bmi(bmi_frame(32767,-32768,32766,32767,-32768,32766),{0,4});
    expect(icm_limits.saturated && bmi_limits.saturated);
    for (int16_t edge : {32767, -32768}) {
        expect(decode_icm(icm_frame(edge,0,0,0,0,0)).saturated);
        expect(decode_bmi(bmi_frame(0,0,edge,0,0,0),{0,4}).saturated);
        expect(decode_icm(icm_frame(0,0,0,edge,0,0)).saturated);
        expect(decode_bmi(bmi_frame(0,0,0,0,edge,0),{0,4}).saturated);
    }
    expect(!decode_icm(icm_frame(32766,-32767,0,0,0,0)).saturated);
    expect(!decode_bmi(bmi_frame(32766,-32767,0,0,0,0),{0,4}).saturated);
    expect(icm_limits.raw[0]==32767 && icm_limits.raw[1]==-32768 && icm_limits.raw[2]==32766);
    expect(bmi_limits.raw[0]==32767 && bmi_limits.raw[1]==-32768 && bmi_limits.raw[2]==32766);
    expect(std::abs(icm_limits.values[0]-32767.0/2048.0)<1e-12);
    expect(std::abs(icm_limits.values[1]+16.0)<1e-12);
    expect(std::abs(icm_limits.values[2]-32766.0/2048.0)<1e-12);
    expect(std::abs(bmi_limits.values[0]-32767.0/2048.0)<1e-12);
    expect(std::abs(bmi_limits.values[1]+16.0)<1e-12);
    expect(std::abs(bmi_limits.values[2]-32766.0/2048.0)<1e-12);
    auto negative_inside=decode_icm(icm_frame(-32767,0,0,0,0,0));
    auto bmi_negative_inside=decode_bmi(bmi_frame(-32767,0,0,0,0,0),{0,4});
    expect(std::abs(negative_inside.values[0]+32767.0/2048.0)<1e-12);
    expect(std::abs(bmi_negative_inside.values[0]+32767.0/2048.0)<1e-12);
    auto old_four_g=decode_icm(icm_frame(8192,-8192,0,0,0,0));
    expect(std::abs(old_four_g.values[0]-4.0)<1e-12 && std::abs(old_four_g.values[1]+4.0)<1e-12);

    expect(!decode_bmi(std::vector<uint8_t>(15),{0,0x80}).valid);
    expect(!decode_icm(std::vector<uint8_t>(14)).valid);
    bool threw=false;try{decode_icm({0});}catch(const std::invalid_argument &){threw=true;}expect(threw);
    expect(signed16(0x80,0)==-32768 && signed16(0x7f,0xff)==32767);
    std::cout<<"IMU wire format, +/-16g scales, endpoints and gyro checks passed\n";
}
