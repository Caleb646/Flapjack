//
// What every pushed-sample sensor model in the Flapjack SIL has in common, so a
// model holds only its own part: register map, encoding, and how its data-ready
// bit clears.
//
// PushedSensor owns the register file, the SamplePushListener the bridge pushes
// into, the per-transaction snapshot, the consumed-sample bookkeeping and the
// data-ready edge. A bus layer below it (SpiPushedSensor or I2cPushedSensor,
// both here) owns the framing and calls BeginTransaction / ReadAt / WriteAt.
//
// Load with `include @Scripts/renode/PushedSensor.cs` after SamplePushListener.cs
// and before any model that derives from it: Renode compiles each include into
// its own assembly, so a base must already be loaded when its subclass compiles.
//
using System;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Sensors
{
    public abstract class PushedSensor : IPeripheral, IDisposable
    {
        // port 0 leaves the socket off: the register file is then whatever the
        // firmware last wrote, which is all a boot smoke test needs.
        //
        // Reset() runs here, before the subclass constructor body, so an
        // override of ResetRegisters may touch only `registers` and statics.
        protected PushedSensor(IMachine machine, int registerCount, int port, int payloadLength)
        {
            this.machine = machine;
            IRQ = new GPIO();
            registers = new byte[registerCount];
            Reset();
            source = new SamplePushListener(this, port, payloadLength, OnSamplePushed);
        }

        // The part's interrupt output. The platform description wires it to the
        // pin the board header names.
        public GPIO IRQ { get; private set; }

        public void Dispose()
        {
            source.Dispose();
        }

        public virtual void Reset()
        {
            ResetRegisters();
            IRQ.Unset();
            Transactions = 0;
            Bytes = 0;
        }

        // Transactions and bytes clocked, for costing the bus path.
        public long Transactions { get; private set; }
        public long Bytes { get; protected set; }

        // Called by the bus layer at the start of every transaction. One snapshot
        // per transaction, so a multi-byte read never mixes two samples - the
        // way real parts shadow their data registers for the length of a read.
        protected void BeginTransaction()
        {
            ActiveSample = source.Latest;
            ActiveCounts = (ActiveSample == null) ? null : Encode(ActiveSample.Payload);
            Transactions++;
        }

        protected byte ReadAt(uint register)
        {
            if(register >= registers.Length)
            {
                this.Log(LogLevel.Warning, "Read from out-of-range register 0x{0:X2}", register);
                return 0;
            }
            return ReadRegister(register);
        }

        protected void WriteAt(uint register, byte value)
        {
            if(register >= registers.Length)
            {
                this.Log(LogLevel.Warning, "Write of 0x{0:X2} to out-of-range register 0x{1:X2}", value, register);
                return;
            }
            WriteRegister(register, value);
        }

        // The model's own part. ReadRegister and WriteRegister see only
        // in-range registers; ActiveSample and ActiveCounts hold this
        // transaction's snapshot (null until the bridge first pushes).
        protected abstract void ResetRegisters();
        protected abstract byte[] Encode(byte[] payload);
        protected abstract byte ReadRegister(uint register);
        protected abstract void WriteRegister(uint register, byte value);
        // Whether the firmware enabled data-ready on the INT pin.
        protected abstract bool DataReadyEnabled { get; }

        // A socket was asked for but nothing has pushed yet. Models report "no
        // data" then, rather than serving an all-zero sample the driver would
        // decode into a real-looking but wrong measurement.
        protected bool AwaitingFirstSample
        {
            get { return source.Active && ActiveSample == null; }
        }

        // Whether a socket was asked for at all (port != 0).
        protected bool SocketActive
        {
            get { return source.Active; }
        }

        protected IMachine Machine
        {
            get { return machine; }
        }

        protected bool IsUnconsumed(PushedSample sample)
        {
            return sample.Sequence != consumedSequence;
        }

        protected void Consume(PushedSample sample)
        {
            consumedSequence = sample.Sequence;
        }

        protected PushedSample Latest
        {
            get { return source.Latest; }
        }

        protected PushedSample ActiveSample { get; private set; }
        protected byte[] ActiveCounts { get; private set; }

        protected readonly byte[] registers;

        // Runs in the time domain for every push, after the receive thread has
        // marshalled it. Set, not pulse: a second sample landing before the
        // driver reads finds the line already high and produces no new edge,
        // which is what a real part does for a sample that was missed.
        protected virtual void OnSampleArrived()
        {
            if(DataReadyEnabled)
            {
                IRQ.Set();
            }
        }

        // Receive thread. A GPIO may only be driven from the time domain, so the
        // edge is marshalled; ExternalWorld is the timestamp Renode uses for
        // events originating outside the emulation.
        private void OnSamplePushed()
        {
            machine.HandleTimeDomainEvent<bool>(unused => OnSampleArrived(), true,
                new TimeStamp(default(TimeInterval), EmulationManager.ExternalWorld));
        }

        private long consumedSequence;

        private readonly IMachine machine;
        private readonly SamplePushListener source;
    }

    //
    // The common SPI framing: an address byte with the read flag in bit 7, then
    // data that auto-increments from it. Some parts clock dummy bytes ahead of
    // the data on a read (BMP390: one); the rest start with the next byte.
    //
    // Chip select is NOT wired to these models. They hang off an SPIMultiplexer,
    // which is constructed with suppressExplicitFinishTransmission and therefore
    // swallows the FinishTransmission that STM32H7_SPI raises at the end of every
    // TSIZE burst - i.e. in the middle of a register access - and forwards
    // exactly one, when CS is released. So FinishTransmission here is a true
    // transaction delimiter, which is the job BMI323.cs has to do from the CS
    // GPIO itself.
    //
    public abstract class SpiPushedSensor : PushedSensor, ISPIPeripheral
    {
        protected SpiPushedSensor(IMachine machine, int registerCount, int port, int payloadLength, int readDummyBytes)
            : base(machine, registerCount, port, payloadLength)
        {
            this.readDummyBytes = readDummyBytes;
        }

        public override void Reset()
        {
            base.Reset();
            expectAddress = true;
        }

        public byte Transmit(byte data)
        {
            Bytes++;

            if(expectAddress)
            {
                address = (uint)(data & AddressMask);
                reading = (data & ReadFlag) != 0;
                dummiesLeft = reading ? readDummyBytes : 0;
                expectAddress = false;
                byteIndex = 0;
                BeginTransaction();
                return 0;
            }

            if(reading)
            {
                if(dummiesLeft > 0)
                {
                    dummiesLeft--;
                    return 0;
                }
                return ReadAt(address + (uint)byteIndex++);
            }

            WriteAt(address + (uint)byteIndex++, data);
            return 0;
        }

        // The multiplexer forwards this once per chip-select release, and also
        // fires it on every already-idle line whenever any other line moves, so
        // it has to be idempotent.
        public void FinishTransmission()
        {
            expectAddress = true;
        }

        private bool expectAddress;
        private bool reading;
        private int dummiesLeft;
        private uint address;
        private int byteIndex;

        private readonly int readDummyBytes;

        private const byte AddressMask = 0x7F;
        private const byte ReadFlag = 0x80;
    }

    //
    // The common I2C register framing: a write's first byte sets the register
    // pointer, the bytes after it write from there, and reads continue from it,
    // auto-incrementing. HAL_I2C_Mem_Read is a pointer write and a repeated-start
    // read; whether the controller model finishes the transmission between the
    // two or not, the pointer carries over.
    //
    // registerBytes is the width of one register: 1 for most parts, 2 for the
    // INA226. The register file is addressed in bytes (pointer x width + offset),
    // so a 16-bit model sees its high byte at the even address.
    //
    public abstract class I2cPushedSensor : PushedSensor, II2CPeripheral
    {
        protected I2cPushedSensor(IMachine machine, int registerCount, int registerBytes, int port, int payloadLength)
            : base(machine, registerCount * registerBytes, port, payloadLength)
        {
            this.registerBytes = registerBytes;
        }

        public override void Reset()
        {
            base.Reset();
            expectPointer = true;
            inTransaction = false;
        }

        public void Write(byte[] data)
        {
            foreach(var b in data)
            {
                Bytes++;
                if(expectPointer)
                {
                    pointer = b;
                    byteIndex = 0;
                    expectPointer = false;
                    Begin();
                    continue;
                }
                WriteAt((uint)(pointer * registerBytes + byteIndex++), b);
            }
        }

        public byte[] Read(int count = 1)
        {
            Begin();
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                Bytes++;
                result[i] = ReadAt((uint)(pointer * registerBytes + byteIndex++));
            }
            return result;
        }

        public void FinishTransmission()
        {
            expectPointer = true;
            inTransaction = false;
        }

        private void Begin()
        {
            if(!inTransaction)
            {
                inTransaction = true;
                BeginTransaction();
            }
        }

        private bool expectPointer;
        private bool inTransaction;
        private int pointer;
        private int byteIndex;

        private readonly int registerBytes;
    }
}
