//
// A minimal BMP581 for the Flapjack SIL: the registers bmp581.c touches, on
// SPI. Facts are from Bosch datasheet BST-BMP581-DS004-13, as in the driver.
//
// The part compensates internally, so unlike BMP390.cs there is no trim to
// invert: the data registers carry temperature as signed 24-bit / 2^16 degC and
// pressure as unsigned 24-bit / 2^6 Pa, and this model only quantises.
//
// Each push is one conversion: INT_STATUS's drdy sets, and the INT pin pulses
// if the firmware enabled it (INT_CONFIG int_en and INT_SOURCE drdy_data_reg_en).
// Reading INT_STATUS clears it, and the power-on-reset flag the driver checks
// after its soft reset. Pulsed is the only INT mode modelled, because it is the
// one bmp581.c configures.
//
// Not modelled: the IIR filter, ODR pacing and deep standby, the FIFO, the
// OOR detector. Config registers read back what was written. OSR_EFF always
// reports the configured oversampling as valid.
//
// Payload, 8 bytes, little endian: pressure float32 in Pa, temperature float32
// in degrees C - the same as BMP390.cs, so the bridge pushes either part alike.
//
// Load with `include @Scripts/renode/BMP581.cs` before the platform description
// that instantiates it, and after PushedSensor.cs.
//
using System;
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    public class BMP581 : SpiPushedSensor
    {
        public BMP581(IMachine machine, int port = 0)
            : base(machine, RegisterCount, port, PayloadLength, readDummyBytes: 0)
        {
        }

        // IRQ, the INT pin, goes to PF10 on flapjack_v4 (BMP581_INT_GPIO_* in the
        // board header).
        protected override bool DataReadyEnabled
        {
            get
            {
                return (registers[IntConfigRegister] & IntEnable) != 0
                    && (registers[IntSourceRegister] & IntSourceDrdy) != 0;
            }
        }

        protected override void OnSampleArrived()
        {
            if(DataReadyEnabled)
            {
                IRQ.Blink();
            }
        }

        protected override byte ReadRegister(uint register)
        {
            var sample = ActiveSample;

            if(register == IntStatusRegister)
            {
                var value = registers[IntStatusRegister];
                registers[IntStatusRegister] = 0;
                if(sample != null)
                {
                    if(IsUnconsumed(sample))
                    {
                        value |= IntDrdy;
                        Consume(sample);
                    }
                }
                else if(!SocketActive)
                {
                    // No socket: always "ready", so a boot smoke test publishes.
                    value |= IntDrdy;
                }
                return value;
            }

            if(register == OsrEffRegister)
            {
                return (byte)(OdrIsValid | (registers[OsrConfigRegister] & OsrMask));
            }

            if(sample != null && register >= TempXlsbRegister && register < TempXlsbRegister + DataLength)
            {
                return ActiveCounts[register - TempXlsbRegister];
            }

            return registers[register];
        }

        protected override void WriteRegister(uint register, byte value)
        {
            if(register == CmdRegister && value == SoftResetCommand)
            {
                ResetRegisters();
                return;
            }

            registers[register] = value;
        }

        protected override void ResetRegisters()
        {
            Array.Clear(registers, 0, registers.Length);
            registers[ChipIdRegister] = ChipId;
            registers[StatusRegister] = StatusNvmReady;
            registers[IntStatusRegister] = IntPor;
        }

        // Pa and degrees C in; six bytes out, temperature then pressure, each 24
        // bit LSB first, as the part lays out 0x1D..0x22.
        protected override byte[] Encode(byte[] payload)
        {
            var pressurePa = BitConverter.ToSingle(payload, 0);
            var temperatureC = BitConverter.ToSingle(payload, 4);

            var rawTemp = Clamp(Math.Round(temperatureC * 65536.0), -(1 << 23), (1 << 23) - 1);
            var rawPress = Clamp(Math.Round(pressurePa * 64.0), 0, (1 << 24) - 1);

            return new[]
            {
                (byte)rawTemp, (byte)(rawTemp >> 8), (byte)(rawTemp >> 16),
                (byte)rawPress, (byte)(rawPress >> 8), (byte)(rawPress >> 16),
            };
        }

        private static int Clamp(double value, int min, int max)
        {
            if(double.IsNaN(value))
            {
                return 0;
            }
            return (int)Math.Max(min, Math.Min(max, value));
        }

        private const int RegisterCount = 0x80;
        private const int PayloadLength = 2 * 4;
        private const uint DataLength = 6;

        private const uint ChipIdRegister = 0x01;
        private const uint IntConfigRegister = 0x14;
        private const uint IntSourceRegister = 0x15;
        private const uint TempXlsbRegister = 0x1D;
        private const uint IntStatusRegister = 0x27;
        private const uint StatusRegister = 0x28;
        private const uint OsrConfigRegister = 0x36;
        private const uint OsrEffRegister = 0x38;
        private const uint CmdRegister = 0x7E;

        private const byte ChipId = 0x50;
        private const byte SoftResetCommand = 0xB6;
        private const byte StatusNvmReady = 1 << 1;
        private const byte IntDrdy = 1 << 0;
        private const byte IntPor = 1 << 4;
        private const byte IntEnable = 1 << 3;
        private const byte IntSourceDrdy = 1 << 0;
        private const byte OdrIsValid = 1 << 7;
        private const byte OsrMask = 0x3F;
    }
}
