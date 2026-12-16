#!/usr/bin/env python3
"""Host regression test for the real backported LSM6DSV/DSK320X driver.

Copies the driver unmodified into a temporary mock-HAL build. Does not model
sensor timing/electrical behavior; hardware validation remains mandatory.
"""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
COMMON = r'''
#pragma once
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <memory>
#include <new>
#include <vector>
#define PACKED __attribute__((packed))
#define NEW_NOTHROW new (std::nothrow)
#define WITH_SEMAPHORE(x) do { (void)(x); } while (0)
#define FUNCTOR_BIND_MEMBER(method, result) [this]() { (this->*method)(); }
#define MIN(a,b) (((a)<(b))?(a):(b))
constexpr float GRAVITY_MSS=9.80665f;
inline float radians(float x) { return x * 0.017453292519943295f; }
inline int16_t constrain_int16(int16_t v,int16_t lo,int16_t hi) { return std::max(lo,std::min(v,hi)); }
using le16_t=uint16_t;
#ifndef le16toh
#define le16toh(v) (v)
#endif
struct Vector3f {
 float x{},y{},z{};
 Vector3f()=default;
 Vector3f(float a,float b,float c):x(a),y(b),z(c){}
 Vector3f operator*(float s) const {return {x*s,y*s,z*s};}
 void zero(){x=y=z=0;}
};
enum Rotation {ROTATION_NONE, ROTATION_ROLL_180_YAW_270};
namespace AP_HAL {
inline uint32_t clock_ms=0;
inline uint32_t millis(){return clock_ms;}
inline uint32_t micros(){return clock_ms*1000;}
inline void panic(const char*){std::abort();}
template<class T> using OwnPtr=std::unique_ptr<T>;
struct Device {
 enum Speed {SPEED_LOW,SPEED_HIGH};
 enum {BUS_TYPE_SPI};
 using PeriodicHandle=void*;
 using PeriodicCb=std::function<void()>;
 struct checkreg {uint8_t regnum{},value{};};
 virtual ~Device()=default;
 virtual bool read_registers(uint8_t,uint8_t*,uint32_t)=0;
 virtual bool write_register(uint8_t,uint8_t,bool=false)=0;
 virtual PeriodicHandle register_periodic_callback(uint32_t,PeriodicCb)=0;
 virtual bool adjust_periodic_callback(PeriodicHandle,uint32_t){return true;}
 virtual bool check_next_register(checkreg&){return true;}
 void set_read_flag(uint8_t f){assert(f==0x80);}
 bool set_speed(Speed){return true;}
 bool setup_checked_registers(uint8_t,uint8_t){return true;}
 void* get_semaphore(){return nullptr;}
 uint8_t bus_type(){return BUS_TYPE_SPI;}
 uint32_t get_bus_id(){return 1;}
 uint32_t get_bus_id_devtype(uint8_t type){return type;}
};
struct SPIDevice:Device {};
struct Scheduler {void delay(uint32_t t){clock_ms+=t;}};
struct Util {
 enum {MEM_DMA_SAFE};
 void* malloc_type(size_t n,int){return std::calloc(1,n);}
 void free_type(void* p,size_t,int){std::free(p);}
};
struct HAL {Scheduler* scheduler;Util* util;};
}
struct AP_InertialSensor {
 uint16_t accel_rate{},gyro_rate{};
 bool get_accel_instance(uint8_t& i){i=0;return true;}
 bool get_gyro_instance(uint8_t& i){i=0;return true;}
 bool register_accel(uint8_t&,uint16_t r,uint32_t){accel_rate=r;return true;}
 bool register_gyro(uint8_t&,uint16_t r,uint32_t){gyro_rate=r;return true;}
};
struct AP_InertialSensor_Backend {
 AP_InertialSensor& _imu;
 uint8_t gyro_instance{},accel_instance{};
 static constexpr uint8_t DEVTYPE_INS_LSM6DSV=0x3E;
 inline static int fast_rate=1;
 inline static std::vector<Vector3f> gyro,accel;
 inline static int gyro_errors=0,accel_errors=0,fifo_resets=0;
 inline static float temp=0;
 inline static Rotation gyro_rotation=ROTATION_NONE,accel_rotation=ROTATION_NONE;
 AP_InertialSensor_Backend(AP_InertialSensor& i):_imu(i){}
 virtual ~AP_InertialSensor_Backend()=default;
 virtual void start()=0;
 virtual bool update()=0;
 virtual bool get_output_banner(char*,uint8_t){return false;}
 bool enable_fast_sampling(uint8_t){return fast_rate>1;}
 uint8_t get_fast_sampling_rate() const {return fast_rate;}
 uint16_t get_loop_rate_hz() const {return 400;}
 void update_accel(uint8_t){}
 void update_gyro(uint8_t){}
 void set_gyro_orientation(uint8_t,Rotation r){gyro_rotation=r;}
 void set_accel_orientation(uint8_t,Rotation r){accel_rotation=r;}
 void _rotate_and_correct_accel(uint8_t,Vector3f&){}
 void _rotate_and_correct_gyro(uint8_t,Vector3f&){}
 void _notify_new_gyro_raw_sample(uint8_t,const Vector3f& v){gyro.push_back(v);}
 void _notify_new_accel_raw_sample(uint8_t,const Vector3f& v){accel.push_back(v);}
 void _inc_accel_error_count(uint8_t){accel_errors++;}
 void _inc_gyro_error_count(uint8_t){gyro_errors++;}
 void _publish_temperature(uint8_t,float t){temp=t;}
 void notify_accel_fifo_reset(uint8_t){fifo_resets++;}
 void notify_gyro_fifo_reset(uint8_t){fifo_resets++;}
 void log_register_change(uint32_t,AP_HAL::Device::checkreg&){}
};
'''
TEST = r'''
#include "mock.h"
#include "AP_InertialSensor_LSM6DSV.h"
AP_HAL::Scheduler scheduler;
AP_HAL::Util util;
const AP_HAL::HAL& hal=*new AP_HAL::HAL{&scheduler,&util};
struct FakeDevice:AP_HAL::SPIDevice {
 uint8_t id,regs[256]{};
 bool fail_read=false,stuck_reset=false,overflow=false,fail_write=false;
 bool powered_down_on_reset=false;
 uint32_t callback_us=0;
 PeriodicCb callback;
 std::deque<uint8_t> fifo;
 explicit FakeDevice(uint8_t i):id(i){regs[0x10]=0x19;regs[0x11]=0x19;regs[0x4e]=0xB8;}
 bool read_registers(uint8_t r,uint8_t* out,uint32_t n) override {
  if(fail_read) return false;
  if(r==0x0f){assert(n==1);*out=id;return true;}
  if(r==0x1e){assert(n==1);*out=3;return true;}
  if(r==0x1b){assert(n==2);const unsigned words=fifo.size()/7;out[0]=words;out[1]=(words>>8)|(overflow?0x40:0);return true;}
  if(r==0x78){assert(n%7==0&&n<=112&&n<=fifo.size());while(n--){*out++=fifo.front();fifo.pop_front();}return true;}
  if(r==0x20){assert(n==2);out[0]=0;out[1]=1;return true;}
  for(uint32_t i=0;i<n;i++)out[i]=regs[r+i];return true;
 }
 bool write_register(uint8_t r,uint8_t v,bool=false) override {
  if(fail_write)return false;
  if(r==0x12&&(v&1)){
   powered_down_on_reset=(regs[0x10]&15)==0&&(regs[0x11]&15)==0&&(id!=0x75||(regs[0x4e]&0xB8)==0);
   assert(powered_down_on_reset);
   regs[r]=stuck_reset?1:0x40;return true;
  }
  if(r==0x0a&&v==0){fifo.clear();overflow=false;}
  regs[r]=v;return true;
 }
 PeriodicHandle register_periodic_callback(uint32_t us,PeriodicCb cb) override {callback_us=us;callback=cb;return this;}
 void frame(uint8_t tag,int16_t x,int16_t y,int16_t z){fifo.push_back(tag<<3);for(int16_t v:{x,y,z}){fifo.push_back(v&255);fifo.push_back(uint16_t(v)>>8);}}
};
int main(){
 using B=AP_InertialSensor_Backend;
 AP_InertialSensor imu;
 auto* dev=new FakeDevice(0x75);
 std::unique_ptr<B> sensor(AP_InertialSensor_LSM6DSV::probe(imu,AP_HAL::OwnPtr<AP_HAL::SPIDevice>(dev),ROTATION_ROLL_180_YAW_270));
 assert(sensor&&dev->powered_down_on_reset);
 assert(dev->regs[0x15]==0x0c); // 2000 dps plus mandatory reserved bit
 assert(dev->regs[0x17]==0x23&&dev->regs[0x18]==8); // 16g + LPF2
 assert(dev->regs[0x62]==1&&dev->regs[0x10]==0x19&&dev->regs[0x11]==0x19);
 sensor->start();
 assert(dev->callback&&dev->callback_us==1000&&imu.gyro_rate==1000&&imu.accel_rate==1000);
 assert(dev->regs[0x09]==0x99&&dev->regs[0x0a]==6);
 assert(B::gyro_rotation==ROTATION_ROLL_180_YAW_270&&B::accel_rotation==B::gyro_rotation);
 AP_HAL::clock_ms+=100;
 dev->frame(1,1000,-1000,0);dev->frame(2,2048,-2048,0);dev->frame(3,0,0,0);
 dev->callback();
 assert(B::gyro.size()==1&&B::accel.size()==1);
 assert(std::fabs(B::gyro[0].x-radians(70))<1e-5&&B::gyro[0].y<0);
 assert(std::fabs(B::accel[0].x-GRAVITY_MSS)<1e-5&&B::accel[0].y<0);
 assert(std::fabs(B::temp-26)<1e-5);
 dev->fail_read=true;dev->callback();assert(B::gyro_errors==1&&B::accel_errors==1);
 dev->fail_read=false;dev->overflow=true;dev->frame(1,1,2,3);dev->callback();
 assert(B::fifo_resets==2&&B::gyro.size()==1&&dev->fifo.empty()&&dev->regs[0x0a]==6);
 // Draining a backlog remains bounded (32 FIFO words per callback).
 for(int i=0;i<40;i++)dev->frame(1,i,0,0);
 dev->callback();assert(dev->fifo.size()==8*7&&B::gyro.size()==33);
 char banner[100];sensor->get_output_banner(banner,sizeof(banner));assert(std::strstr(banner,"LSM6DSK320X"));
 sensor.reset();
 B::fast_rate=8;
 dev=new FakeDevice(0x70);
 sensor.reset(AP_InertialSensor_LSM6DSV::probe(imu,AP_HAL::OwnPtr<AP_HAL::SPIDevice>(dev)));
 assert(sensor&&dev->regs[0x15]==4);sensor->start();
 assert(dev->callback_us==125&&dev->regs[0x10]==0x1c&&dev->regs[0x09]==0xcc);
 sensor.reset();
 assert(!AP_InertialSensor_LSM6DSV::probe(imu,AP_HAL::OwnPtr<AP_HAL::SPIDevice>(new FakeDevice(0xff))));
 dev=new FakeDevice(0x75);dev->stuck_reset=true;
 auto before=AP_HAL::millis();
 assert(!AP_InertialSensor_LSM6DSV::probe(imu,AP_HAL::OwnPtr<AP_HAL::SPIDevice>(dev)));
 assert(AP_HAL::millis()-before<1000);
 dev=new FakeDevice(0x75);dev->fail_write=true;
 assert(!AP_InertialSensor_LSM6DSV::probe(imu,AP_HAL::OwnPtr<AP_HAL::SPIDevice>(dev)));
 std::puts("PASS: chip IDs, reset sequencing/timeout, scale/ODR, FIFO decoding/overflow/bounds, SPI failure, rotation, temperature");
}
'''
with tempfile.TemporaryDirectory(prefix='ot10-imu-') as directory:
    p=Path(directory)
    (p/'mock.h').write_text(COMMON)
    for name in ['AP_InertialSensor.h','AP_InertialSensor_Backend.h','AP_HAL/AP_HAL.h','AP_HAL/SPIDevice.h','AP_BoardConfig/AP_BoardConfig.h','AP_HAL/utility/sparse-endian.h','AP_Math/AP_Math.h']:
        target=p/name; target.parent.mkdir(exist_ok=True,parents=True);target.write_text('#include "mock.h"\n')
    for ext in ['cpp','h']:
        shutil.copyfile(ROOT/f'libraries/AP_InertialSensor/AP_InertialSensor_LSM6DSV.{ext}',p/f'AP_InertialSensor_LSM6DSV.{ext}')
    (p/'test.cpp').write_text(TEST)
    exe=p/'test'
    subprocess.run([os.environ.get('CXX','g++'),'-std=c++17','-O1','-g','-fsanitize=undefined','-DAP_INERTIALSENSOR_LSM6DSV_ENABLED=1','-I',str(p),str(p/'test.cpp'),str(p/'AP_InertialSensor_LSM6DSV.cpp'),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
