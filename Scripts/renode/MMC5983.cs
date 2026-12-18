//
// A minimal MMC5983MA for the Flapjack SIL: the SPI framing, an 8-bit register
// file, and the registers whose *values* mmc5983.c actually checks. Enough for
// Mmc5983_HwInit to complete and for Mmc5983_Read to stream field samples.
//
// Not modelled: the temperature channel, the set/reset coil, the interrupt
// pins, the selftest thresholds, the ODR pacing. Config registers read back
// whatever was written, so the driver's writes are accepted without comment.
//
// Load with `include @Scripts/renode/MMC5983.cs` before the platform
// description that instantiates it, and after PushedSensor.cs.
//
// Payload, 12 bytes, little endian: field x,y,z float32 in GAUSS, die frame
// as mmc5983.c reports it (right-handed). The real part reports Z mirrored and
// the driver undoes it, so this model mirrors Z on the way in, as the part
// would. Gauss rather than a unit vector because the part has a real full
// scale (+/-8 G over 18 bits) and mmc5983.c divides by it - feeding a unit
// vector would quietly assert that Earth's field saturates the part. Nothing
// downstream cares about the magnitude: MadgwickFilter_Update_9DOF_
// renormalises the vector before using it.
//
// The SPI framing (no dummy byte: a read returns register contents starting
// with the very next byte, which is why mmc5983.c uses SpiDev_ReadRegister
// directly instead of bmp390.c's offset buffer) and the push plumbing are
// SpiPushedSensor's; see PushedSensor.cs.
//
using System;
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    public class MMC5983 : SpiPushedSensor
    {
        public MMC5983(IMachine machine, int port = 0)
            : base(machine, RegisterCount, port, PayloadLength, readDummyBytes: 0)
        {
        }

        // IRQ, the INT pin, goes to PF3 on flapjack_v1 (MMC5983_INT_GPIO_* in
        // the board header). Raised only when the firmware set INT_meas_done_en - the write
        // Mmc5983_HwInit makes to INT_CTRL_0.
        protected override bool DataReadyEnabled
        {
            get { return (registers[IntCtrl0Register] & IntMeasDoneEnable) != 0; }
        }

        protected override byte ReadRegister(uint register)
        {
            var sample = ActiveSample;
            if(sample == null)
            {
                // Mid-scale would read as a zero field and give the heading a
                // direction it has not measured.
                if(AwaitingFirstSample && register == StatusRegister)
                {
                    return 0;
                }
                return registers[register];
            }

            if(register == StatusRegister)
            {
                return (byte)(IsUnconsumed(sample) ? MeasMDone : 0);
            }

            if(register < DataLength)
            {
                // NOT consumed here. Unlike the BMI323 and BMP390, this part does
                // not clear Meas_M_Done when the output registers are read - the
                // datasheet says the bit "will remain 1 till next measurement"
                // and that writing 1 into it clears the interrupt. A driver that
                // never writes it sees drdy stuck high, which is the real
                // failure and worth reproducing rather than papering over.
                return ActiveCounts[register];
            }

            return registers[register];
        }

        protected override void WriteRegister(uint register, byte value)
        {
            if(register == IntCtrl1Register && (value & SwReset) != 0)
            {
                ResetRegisters();
                return;
            }

            // Write-1-to-clear Meas_M_Done: this acknowledges the sample and
            // drops the INT pin, re-arming it for the next one.
            if(register == StatusRegister && (value & MeasMDone) != 0)
            {
                var latest = Latest;
                if(latest != null)
                {
                    Consume(latest);
                }
                IRQ.Unset();
                return;
            }

            registers[register] = value;
        }

        protected override void ResetRegisters()
        {
            Array.Clear(registers, 0, registers.Length);
            registers[ProductIdRegister] = ProductId;
            // Meas_M_Done. Mmc5983_Read reports eSTATUS_BUSY while this is clear,
            // so a register file with nothing pushing must answer "ready" or
            // Mag_Task publishes nothing at all. Once the bridge pushes, this
            // becomes "a new sample arrived since the last data read".
            registers[StatusRegister] = MeasMDone;
        }

        // Gauss in, 18-bit counts out, laid out the way the part puts them on
        // the wire: high byte, low byte, then the shared low-2-bit byte.
        protected override byte[] Encode(byte[] payload)
        {
            var counts = new byte[DataLength];
            var low = 0;
            for(var i = 0; i < 3; i++)
            {
                var gauss = BitConverter.ToSingle(payload, i * 4);
                var raw = ToCounts(i == 2 ? -gauss : gauss);
                counts[i * 2] = (byte)(raw >> 10);
                counts[i * 2 + 1] = (byte)((raw >> 2) & 0xFF);
                // X occupies bits 7:6, Y 5:4, Z 3:2 of the shared byte.
                low |= (raw & 0x3) << (6 - i * 2);
            }
            counts[6] = (byte)low;
            return counts;
        }

        // Unsigned 18-bit with zero field at mid-scale, so the midpoint is both
        // the offset and the full-scale divisor - the same pair mmc5983.c undoes.
        private static int ToCounts(float gauss)
        {
            var counts = (int)Math.Round(gauss * MidScale / FullScaleGauss) + MidScale;
            return Math.Max(0, Math.Min(MaxCount, counts));
        }

        private const int RegisterCount = 0x30;

        private const int PayloadLength = 3 * 4;
        private const uint DataLength = 7;      // X/Y/Z high+low, then their shared low-2-bit byte

        private const int MidScale = 1 << 17;
        private const int MaxCount = (1 << 18) - 1;
        private const float FullScaleGauss = 8f;

        private const uint StatusRegister = 0x08;
        private const uint IntCtrl0Register = 0x09;
        private const uint IntCtrl1Register = 0x0A;
        private const uint ProductIdRegister = 0x2F;

        private const byte MeasMDone = 1 << 0;
        // INT_CTRL_0 bit 2 = INT_meas_done_en.
        private const byte IntMeasDoneEnable = 1 << 2;
        private const byte SwReset = 1 << 7;
        private const byte ProductId = 0x30;
    }
}
