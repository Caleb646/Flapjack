//
// Records an LED pin for the Flapjack SIL: one CSV line per change, with the
// virtual time, so a run can be checked against the patterns the heartbeat
// task drives (Firmware/CLAUDE.md, "The status LEDs"). Renode's stock LED only
// logs its changes at a level that buries everything else.
//
// One instance per LED, registered on its GPIO port like a stock LED and fed
// by that port's pin. All instances can share one file: each line is
// `seconds,name,0|1`, appended as it happens. LogFile is set from the machine
// script; empty leaves recording off.
//
// Pins are recorded as levels, which is "on" for V4's LEDs: each pin drives its
// LED's anode (devices/led.c).
//
using System;
using System.Globalization;
using System.IO;
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    public class LedRecorder : IGPIOReceiver
    {
        public LedRecorder(IMachine machine, string name)
        {
            this.machine = machine;
            this.name = name;
        }

        public string LogFile { get; set; } = "";

        public void OnGPIO(int number, bool value)
        {
            if(value == state)
            {
                return;
            }
            state = value;
            if(string.IsNullOrEmpty(LogFile))
            {
                return;
            }
            var seconds = machine.ElapsedVirtualTime.TimeElapsed.TotalSeconds;
            File.AppendAllText(LogFile, string.Format(CultureInfo.InvariantCulture,
                "{0:F6},{1},{2}\n", seconds, name, value ? 1 : 0));
        }

        public void Reset()
        {
            state = false;
        }

        private bool state;

        private readonly IMachine machine;
        private readonly string name;
    }
}
