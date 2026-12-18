//
// A minimal IST8310 for the Flapjack SIL: the registers ist8310.c touches, on
// I2C. Facts are from the Isentek datasheet v1.2, as in the driver.
//
// The part has no continuous mode. Each write of 1 to CNTL1 starts ONE
// measurement, which completes ConversionMs later (16x averaging): the data
// registers latch the newest pushed field, STAT1 DRDY sets and the DRDY pin
// rises. Reading the data registers clears both. So the FC, not the bridge,
// sets the mag rate here, which is the part's real behaviour; the bridge only
// keeps the field current.
//
// Not modelled: the temperature channel, the self-test, CNTL2's pin polarity
// (DRP) - the driver keeps the reset value, active high, which is what this
// model drives.
//
// Payload, 12 bytes, little endian: field x,y,z float32 in GAUSS, die frame as
// ist8310.c reports it (right-handed). The part's own axes are left-handed
// (datasheet 2.2) and the driver negates Y to undo that, so this model negates
// Y on the way in, as the part would.
//
// Load with `include @Scripts/renode/IST8310.cs` before the platform
// description that instantiates it, and after PushedSensor.cs.
//
using System;
using Antmicro.Renode.Core;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Sensors
{
    public class IST8310 : I2cPushedSensor
    {
        public IST8310(IMachine machine, int port = 0)
            : base(machine, RegisterCount, 1, port, PayloadLength)
        {
        }

        // IRQ is the DRDY pin -> PF3 on flapjack_v4 (IST8310_INT_GPIO_* in the
        // board header). Driven only while CNTL2's DREN bit, set at reset, is on.
        protected override bool DataReadyEnabled
        {
            get { return (registers[Cntl2Register] & DataReadyEnable) != 0; }
        }

        // Pushes only keep the field current; a measurement, not a push, raises DRDY.
        protected override void OnSampleArrived()
        {
        }

        protected override byte ReadRegister(uint register)
        {
            if(register >= DataXLowRegister && register < DataXLowRegister + DataLength)
            {
                registers[Stat1Register] &= unchecked((byte)~Stat1Drdy);
                IRQ.Unset();
                return measured[register - DataXLowRegister];
            }
            return registers[register];
        }

        protected override void WriteRegister(uint register, byte value)
        {
            if(register == Cntl2Register && (value & SoftReset) != 0)
            {
                ResetRegisters();
                IRQ.Unset();
                return;
            }

            if(register == Cntl1Register && value == SingleMeasurement)
            {
                StartMeasurement();
                return;
            }

            registers[register] = value;
        }

        protected override void ResetRegisters()
        {
            Array.Clear(registers, 0, registers.Length);
            Array.Clear(measured, 0, measured.Length);
            registers[WaiRegister] = WaiValue;
            registers[Cntl2Register] = DataReadyEnable | DataReadyActiveHigh;
            // A measurement in flight when the part resets never completes.
            measurementId++;
            measuring = false;
        }

        // Gauss in, signed 16-bit counts out, X/Y/Z each low byte first.
        protected override byte[] Encode(byte[] payload)
        {
            var counts = new byte[DataLength];
            for(var i = 0; i < 3; i++)
            {
                var gauss = BitConverter.ToSingle(payload, i * 4);
                if(i == 1)
                {
                    gauss = -gauss;
                }
                var raw = ToCounts(gauss);
                counts[i * 2] = (byte)raw;
                counts[i * 2 + 1] = (byte)(raw >> 8);
            }
            return counts;
        }

        private static int ToCounts(float gauss)
        {
            var counts = (int)Math.Round(gauss * MicroteslaPerGauss / MicroteslaPerCount);
            return Math.Max(short.MinValue, Math.Min(short.MaxValue, counts));
        }

        // Runs on the emulation thread (a register write), so scheduling in
        // virtual time from here is safe.
        private void StartMeasurement()
        {
            if(measuring)
            {
                return;
            }
            measuring = true;
            var id = measurementId;
            Machine.ScheduleAction(TimeInterval.FromMilliseconds(ConversionMs), _ => CompleteMeasurement(id));
        }

        private void CompleteMeasurement(long id)
        {
            if(id != measurementId)
            {
                return;
            }
            measuring = false;

            var sample = Latest;
            if(sample == null)
            {
                // A socket with nothing pushed yet has no field to report; the
                // driver re-triggers after three empty reads. Without a socket
                // the registers stay zero and the measurement still completes,
                // which is all a boot smoke test needs.
                if(SocketActive)
                {
                    return;
                }
            }
            else
            {
                Array.Copy(Encode(sample.Payload), measured, DataLength);
            }

            registers[Stat1Register] |= Stat1Drdy;
            if(DataReadyEnabled)
            {
                IRQ.Set();
            }
        }

        private bool measuring;
        private long measurementId;
        private readonly byte[] measured = new byte[DataLength];

        private const int RegisterCount = 0x50;
        private const int PayloadLength = 3 * 4;
        private const int DataLength = 6;
        private const ulong ConversionMs = 6;

        private const float MicroteslaPerGauss = 100f;
        private const float MicroteslaPerCount = 0.3f;

        private const uint WaiRegister = 0x00;
        private const uint Stat1Register = 0x02;
        private const uint DataXLowRegister = 0x03;
        private const uint Cntl1Register = 0x0A;
        private const uint Cntl2Register = 0x0B;

        private const byte WaiValue = 0x10;
        private const byte Stat1Drdy = 1 << 0;
        private const byte SingleMeasurement = 0x01;
        private const byte SoftReset = 1 << 0;
        private const byte DataReadyActiveHigh = 1 << 2;
        private const byte DataReadyEnable = 1 << 3;
    }
}
