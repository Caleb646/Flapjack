//
// A minimal INA226 for the Flapjack SIL: the registers ina226.c touches, on
// I2C, 16-bit big-endian. Facts are from the TI datasheet, as in the driver.
//
// Each push is one conversion and sets CVRF (MASK/ENABLE bit 3); reading
// MASK/ENABLE clears it. BUS is the pushed voltage in 1.25 mV steps. CURRENT is
// computed the way the part computes it, SHUNT x CALIBRATION / 2048, from the
// shunt voltage the pushed current drops across the power board's 0.5 mOhm
// shunt - so the firmware's CALIBRATION value is exercised, not assumed.
//
// The push also carries the +5V_EXT fault flag, which this model drives onto
// ExtFault (wired to EXT_FAULT, PH15, active low). That line is the TPS2553's,
// not the INA226's; it rides here because both sit on the power board, and it
// saves the bridge a fourth sample socket.
//
// Not modelled: POWER, the averaging and conversion times, the ALERT pin
// (BATT_ALERT, which the firmware does not read).
//
// Payload, 12 bytes, little endian: bus volts, current amps (positive
// discharging), +5V_EXT fault (0 or 1), each float32.
//
// Load with `include @Scripts/renode/INA226.cs` before the platform
// description that instantiates it, and after PushedSensor.cs.
//
using System;
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    public class INA226 : I2cPushedSensor
    {
        public INA226(IMachine machine, int port = 0)
            : base(machine, RegisterCount, 2, port, PayloadLength)
        {
        }

        // EXT_FAULT, low while +5V_EXT is overloaded. High until a push says
        // otherwise, as the board's pull-up holds it.
        public GPIO ExtFault { get; } = new GPIO();

        // The ALERT pin is not wired.
        protected override bool DataReadyEnabled
        {
            get { return false; }
        }

        protected override void OnSampleArrived()
        {
            var sample = Latest;
            if(sample == null)
            {
                return;
            }
            if(BitConverter.ToSingle(sample.Payload, 8) != 0f)
            {
                ExtFault.Unset();
            }
            else
            {
                ExtFault.Set();
            }
        }

        // Byte-addressed: the high byte of register r is at 2r. The whole word
        // is worked out on the high byte and its low byte kept for the next read,
        // so a 16-bit read sees one consistent value.
        protected override byte ReadRegister(uint address)
        {
            if((address & 1) != 0)
            {
                return pendingLow;
            }
            var value = ReadWord(address / 2);
            pendingLow = (byte)value;
            return (byte)(value >> 8);
        }

        // A register takes the write when its low byte arrives.
        protected override void WriteRegister(uint address, byte value)
        {
            registers[address] = value;
            if((address & 1) == 0)
            {
                return;
            }
            var register = address / 2;
            if(register == ConfigRegister && (Word(register) & ConfigReset) != 0)
            {
                ResetRegisters();
            }
        }

        protected override void ResetRegisters()
        {
            Array.Clear(registers, 0, registers.Length);
            SetWord(ConfigRegister, ConfigDefault);
            SetWord(ManufacturerIdRegister, ManufacturerId);
            SetWord(DieIdRegister, DieId);
        }

        // Bus counts, then shunt counts, as two 16-bit words.
        protected override byte[] Encode(byte[] payload)
        {
            var busVolts = BitConverter.ToSingle(payload, 0);
            var amps = BitConverter.ToSingle(payload, 4);
            var bus = Clamp(Math.Round(busVolts / BusVoltsPerCount), 0, 0x7FFF);
            var shunt = Clamp(Math.Round(amps * ShuntOhms / ShuntVoltsPerCount), short.MinValue, short.MaxValue);
            return new[] { (byte)(bus >> 8), (byte)bus, (byte)(shunt >> 8), (byte)shunt };
        }

        private ushort ReadWord(uint register)
        {
            var sample = ActiveSample;
            switch(register)
            {
                case MaskEnableRegister:
                {
                    var value = Word(register);
                    if(sample != null ? IsUnconsumed(sample) : !SocketActive)
                    {
                        value |= ConversionReady;
                    }
                    if(sample != null)
                    {
                        Consume(sample);
                    }
                    return value;
                }
                case BusVoltageRegister:
                    return (sample == null) ? (ushort)0 : (ushort)((ActiveCounts[0] << 8) | ActiveCounts[1]);
                case ShuntVoltageRegister:
                    return (sample == null) ? (ushort)0 : (ushort)((ActiveCounts[2] << 8) | ActiveCounts[3]);
                case CurrentRegister:
                {
                    if(sample == null)
                    {
                        return 0;
                    }
                    var shunt = (short)((ActiveCounts[2] << 8) | ActiveCounts[3]);
                    var current = Clamp(Math.Floor(shunt * (double)Word(CalibrationRegister) / 2048.0), short.MinValue, short.MaxValue);
                    return (ushort)current;
                }
                default:
                    return Word(register);
            }
        }

        private ushort Word(uint register)
        {
            return (ushort)((registers[register * 2] << 8) | registers[register * 2 + 1]);
        }

        private void SetWord(uint register, ushort value)
        {
            registers[register * 2] = (byte)(value >> 8);
            registers[register * 2 + 1] = (byte)value;
        }

        private static int Clamp(double value, int min, int max)
        {
            if(double.IsNaN(value))
            {
                return 0;
            }
            return (int)Math.Max(min, Math.Min(max, value));
        }

        private byte pendingLow;

        private const int RegisterCount = 0x100;
        private const int PayloadLength = 3 * 4;

        private const double BusVoltsPerCount = 0.00125;
        private const double ShuntVoltsPerCount = 0.0000025;
        // The power board's shunt (Design/V4/plan.md); the firmware's CAL 0x0800 assumes it.
        private const double ShuntOhms = 0.0005;

        private const uint ConfigRegister = 0x00;
        private const uint ShuntVoltageRegister = 0x01;
        private const uint BusVoltageRegister = 0x02;
        private const uint CurrentRegister = 0x04;
        private const uint CalibrationRegister = 0x05;
        private const uint MaskEnableRegister = 0x06;
        private const uint ManufacturerIdRegister = 0xFE;
        private const uint DieIdRegister = 0xFF;

        private const ushort ConfigDefault = 0x4127;
        private const ushort ConfigReset = 0x8000;
        private const ushort ConversionReady = 1 << 3;
        private const ushort ManufacturerId = 0x5449;
        private const ushort DieId = 0x2260;
    }
}
