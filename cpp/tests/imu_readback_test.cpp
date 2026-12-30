#include "../imu/sensors.hpp"
#include "bmi2.h"
#include "bmi270.h"
#include <array>
#include <iostream>
#include <stdexcept>
#include <string>
#include <unordered_map>

namespace {
void expect(bool ok,const std::string &message) {
    if(!ok)throw std::runtime_error(message);
}
enum class BmiFault { none, accel_odr, accel_range, gyro_odr, gyro_range };
BmiFault bmi_fault=BmiFault::none;
unsigned bmi_config_reads=0;
bmi2_sens_config bmi_written[2]{};

struct SpiState {
    std::array<uint8_t,256> regs{};
    std::array<bool,256> written{};
    uint8_t fault_reg=0;
    uint8_t fault_mask=1;
    bool fault_once=true;
};
std::unordered_map<dual_imu::Spi *,SpiState> spi_states;

void reset_bmi(BmiFault fault) {
    bmi_fault=fault;
    bmi_config_reads=0;
    bmi_written[0]={};
    bmi_written[1]={};
}
}

namespace dual_imu {
Spi::Spi(const std::string &,CarrierV11 *) : cs_(nullptr) {
    auto &state=spi_states[this];
    state.regs.fill(0);
    state.regs[0x75]=0x47;
    state.regs[0x00]=0x24;
}
Spi::~Spi(){spi_states.erase(this);}
std::vector<uint8_t> Spi::transfer(const std::vector<uint8_t> &tx) {
    auto &state=spi_states.at(this);
    std::vector<uint8_t> rx(tx.size(),0);
    if(tx.empty())return rx;
    const uint8_t address=static_cast<uint8_t>(tx[0]&0x7f);
    for(size_t i=1;i<tx.size();++i)rx[i]=state.regs[static_cast<uint8_t>(address+i-1)];
    return rx;
}
std::vector<uint8_t> Spi::read(uint8_t reg,size_t count,size_t dummy) {
    std::vector<uint8_t> data(count,0);
    for(size_t i=0;i<count;++i)data[i]=byte(static_cast<uint8_t>(reg+i),dummy);
    return data;
}
uint8_t Spi::byte(uint8_t reg,size_t) {
    auto &state=spi_states.at(this);
    const auto value=state.regs[reg];
    if(reg==state.fault_reg && state.written[reg] && state.fault_once) {
        state.fault_once=false;
        return static_cast<uint8_t>(value^state.fault_mask);
    }
    return value;
}
void Spi::write(uint8_t reg,const uint8_t *data,size_t size) {
    auto &state=spi_states.at(this);
    for(size_t i=0;i<size;++i) {
        const auto address=static_cast<uint8_t>(reg+i);
        state.regs[address]=data[i];
        state.written[address]=true;
        if(address==0x7e && data[i]==0xb6) {
            state.regs[0x21]=0;
            state.regs[0x7d]=0;
            state.regs[0x41]=0;
        }
    }
}
void Spi::write(uint8_t reg,uint8_t value) {
    write(reg,&value,1);
}
void Spi::close() {}
void check(bool ok,const std::string &message) {if(!ok)throw std::runtime_error(message);}
void delay_us(unsigned) {}
uint64_t monotonic_ns(){return 0;}
}

extern "C" int8_t bmi270_init(bmi2_dev *dev) {
    dev->config_size=1;
    auto &state=spi_states.at(static_cast<dual_imu::Spi *>(dev->intf_ptr));
    state.regs[0x21]=BMI2_INIT_OK;
    return BMI2_OK;
}
extern "C" int8_t bmi2_set_adv_power_save(uint8_t,bmi2_dev *) {return BMI2_OK;}
extern "C" int8_t bmi2_get_sensor_config(bmi2_sens_config *config,uint8_t count,bmi2_dev *) {
    ++bmi_config_reads;
    for(uint8_t i=0;i<count;++i) {
        if(bmi_config_reads>1)config[i]=bmi_written[i];
        if(bmi_config_reads>1) {
            if(i==0 && bmi_fault==BmiFault::accel_odr)config[i].cfg.acc.odr^=1;
            if(i==0 && bmi_fault==BmiFault::accel_range)config[i].cfg.acc.range^=1;
            if(i==1 && bmi_fault==BmiFault::gyro_odr)config[i].cfg.gyr.odr^=1;
            if(i==1 && bmi_fault==BmiFault::gyro_range)config[i].cfg.gyr.range^=1;
        }
    }
    return BMI2_OK;
}
extern "C" int8_t bmi2_set_sensor_config(bmi2_sens_config *config,uint8_t count,bmi2_dev *dev) {
    for(uint8_t i=0;i<count;++i)bmi_written[i]=config[i];
    auto &state=spi_states.at(static_cast<dual_imu::Spi *>(dev->intf_ptr));
    for(uint8_t i=0;i<count;++i) {
        if(config[i].type==BMI2_ACCEL) {
            state.regs[0x41]=config[i].cfg.acc.range;
            state.written[0x41]=true;
        }
    }
    return BMI2_OK;
}
extern "C" int8_t bmi2_sensor_enable(const uint8_t *,uint8_t,bmi2_dev *dev) {
    auto &state=spi_states.at(static_cast<dual_imu::Spi *>(dev->intf_ptr));
    state.regs[0x7d]=0x06;
    return BMI2_OK;
}

static void check_icm_success() {
    dual_imu::Spi spi("");
    dual_imu::Icm42688 sensor(spi);
    sensor.initialize();
    expect(sensor.configuration["who_am_i"]==0x47,"ICM identity absent from final snapshot");
    expect(sensor.configuration["accel_range_g"]==16,"ICM snapshot did not report +/-16g");
    expect(sensor.configuration["odr_hz"]==200,"ICM snapshot ODR mismatch");
    expect(spi_states.at(&spi).regs[0x50]==0x07,"ICM simulated accel register did not retain +/-16g/200Hz");
    bool accel_snapshot=false,gyro_snapshot=false;
    for(const auto &entry:sensor.configuration["registers"]) {
        if(entry["address"]==0x50)accel_snapshot=entry["value"]==0x07;
        if(entry["address"]==0x4f)gyro_snapshot=entry["value"]==0x47;
    }
    expect(accel_snapshot && gyro_snapshot,"ICM final register snapshot did not match verified settings");
    sensor.stop();
    expect(spi_states.at(&spi).regs[0x4e]==0,"ICM did not restore its idle state");
}
static void check_icm_fault(uint8_t address,uint8_t mask) {
    dual_imu::Spi spi("");
    // Inject only the configured register readback, leaving identity, idle state and writes intact.
    auto &state=spi_states.at(&spi);
    state.fault_reg=address;
    state.fault_mask=mask;
    dual_imu::Icm42688 sensor(spi);
    bool failed=false;
    try{sensor.initialize();}
    catch(const std::exception &error) {
        failed=std::string(error.what())=="ICM configuration readback mismatch";
    }
    expect(failed,"ICM did not fail specifically at injected register readback");
    expect(!state.fault_once,"ICM injected readback fault was not consumed");
    sensor.stop();
}
static void check_bmi_success() {
    reset_bmi(BmiFault::none);
    dual_imu::Spi spi("");
    dual_imu::Bmi270 sensor(spi);
    sensor.initialize();
    expect(sensor.configuration["chip_id"]==0x24,"BMI identity absent from snapshot");
    expect(sensor.configuration["accel_range_g"]==16,"BMI snapshot did not report +/-16g");
    expect(sensor.configuration["odr_hz"]==200,"BMI snapshot ODR mismatch");
    expect(bmi_written[0].cfg.acc.range==BMI2_ACC_RANGE_16G,"BMI accel request was not +/-16g");
    bool range_snapshot=false;
    for(const auto &entry:sensor.configuration["registers"])
        if(entry["address"]==0x41)range_snapshot=entry["value"]==BMI2_ACC_RANGE_16G;
    expect(range_snapshot,"BMI final register snapshot did not match verified range");
    auto &state=spi_states.at(&spi);
    expect(state.regs[0x21]==BMI2_INIT_OK && (state.regs[0x7d]&15)==0x06,
           "BMI simulated initialization or sensor enable was not reflected in registers");
    sensor.stop();
    expect((state.regs[0x21]&15)==0 && (state.regs[0x7d]&15)==0,
           "BMI reset did not restore uninitialized suspend");
}
static void check_bmi_fault(BmiFault fault) {
    reset_bmi(fault);
    dual_imu::Spi spi("");
    dual_imu::Bmi270 sensor(spi);
    bool failed=false;
    try{sensor.initialize();}
    catch(const std::exception &error) {
        failed=std::string(error.what())=="BMI ODR/range readback mismatch";
    }
    expect(failed,"BMI did not fail specifically at injected final configuration readback");
    expect(bmi_config_reads==2,"BMI fault did not reach the final configuration readback");
    sensor.stop();
}
static void check_bmi_snapshot_range_fault() {
    reset_bmi(BmiFault::none);
    dual_imu::Spi spi("");
    auto &state=spi_states.at(&spi);
    state.fault_reg=0x41;
    state.fault_mask=1;
    dual_imu::Bmi270 sensor(spi);
    bool failed=false;
    try{sensor.initialize();}
    catch(const std::exception &error) {
        failed=std::string(error.what())=="BMI accel range changed in final register snapshot";
    }
    expect(failed && bmi_config_reads==2 && !state.fault_once,
           "BMI did not reject the injected final register range mismatch");
    sensor.stop();
}
int main() {
    check_icm_success();
    check_icm_fault(0x4f,0x01); // Gyro ODR.
    check_icm_fault(0x4f,0x20); // Gyro range.
    check_icm_fault(0x50,0x01); // Accelerometer ODR.
    check_icm_fault(0x50,0x20); // Accelerometer range.
    check_bmi_success();
    check_bmi_fault(BmiFault::accel_odr);
    check_bmi_fault(BmiFault::accel_range);
    check_bmi_fault(BmiFault::gyro_odr);
    check_bmi_fault(BmiFault::gyro_range);
    check_bmi_snapshot_range_fault();
    std::cout<<"IMU simulated initialization and injected readback checks passed\n";
}
