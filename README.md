# BLDC Motor Controller - FOC

> FOC implementation from scratch (learning project) - v0.1 Basic FOC

**MCU:** STM32F405RG  
**Board:** Makerbase MKSESC MINI v6.7 pro
**Motor:** BDUAV 140Kv, 7 pole pairs, 24V  
**Status:** In development - speed loop + current loop working

---

## 1. What is this project?

- BLDC motor control using FOC (Field Oriented Control)
- Built on vendor hardware + vendor driver HAL
- Goal: learn and implement FOC from scratch, no pre-built FOC library

---

## 2. Hardware

### 2.1 Vendor hardware (Open Source Hardware)

- Board: Makerbase MKSESC MINI v6.7 pro  
- Vendor driver only used for: peripheral init / PWM / ADC / ...

### 2.2 Parts I made myself

- FOC: Clarke / Park / Inverse Park  
- Current loop Id / Iq 
- SVPWM  

### 2.3 Test setup

- Power supply: 24V  
- Motor: BDUAV 140Kv, 7 pole pairs  

---

## 3. FOC Architecture

```
 -> Iq Ref
 -> Current PI (Id / Iq)
 -> Inverse Park
 -> SVPWM
 -> Inverter -> Motor
 -> Encoder / Hall -> Clarke / Park -> feedback
```

**Short explanation:**
- Angle source: AS5047P encoder (SPI, 14-bit)  
- Current source: 3 shunt resistors + ADC, sampled inside the PWM cycle  

---

## 4. Done

- [x] Clarke / Park / Inverse Park  
- [x] Current loop Id / Iq  
- [x] SVPWM  

---

## 5. Not done / On going

- [ ] Optimize FOC algorithm in ISR (current time ~ 17 us)
- [ ] Current filtering: LPF / Moving Average, cutoff frequency TBD  
- [ ] Angle filtering / estimation: PLL for encoder / Observer for sensorless  
- [ ] Anti-windup for PI  
- [ ] Current limit / Overcurrent, overtemperature protection  
- [ ] Speed loop and position loop
- [ ] Speed ramp: Accel / Decel profile  


---

## 7. Repo Structure

```
Core/
  Inc/          CMSIS config, HAL config, peripheral headers
  Src/          main.c, tasks, ISRs, peripheral init, syscalls
Drivers/
  foc/          FOC core: Clarke, Park, PI, SVPWM, control state machine
  six_steps/    Six-step commutation + Hall sensor commutation
  hardware_api/ Thin HAL wrappers: ADC, SPI, Timer, Sensor, Log, DRV8301, AS5047P
  drivers/      PID, DRV8301
  STM32F4xx_HAL_Driver/   ST HAL (vendor, kept original, not modified)
  CMSIS/        ARM CMSIS (vendor, kept original, not modified)
USB_DEVICE/     STM32 USB CDC device (vendor, kept original)
Docs/           USB CDC speed monitor tool
```
