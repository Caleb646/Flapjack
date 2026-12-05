//
// A UART socket terminal that sends from the emulation thread.
//
// Renode's ServerSocketTerminal queues every byte the UART transmits and sends
// it from a writer thread, which busy-polls that queue for 60 ms after each wake
// (SocketServerProvider.MaxReadThreadPoolingTimeMs). The FC transmits on USART1
// every control step, so that thread never rests. Two consequences for the SIL
// (LockstepResearch.md 9.1):
//
//   - it costs every flight a host core, and at one core per flight the run
//     slows ~25x while the emulation, the bridge and the spinner share it;
//   - under full host load it falls behind, so part of a step's output reaches
//     the bridge after RunFor has returned, and a lock-stepped bridge applies
//     those actuator frames a tick late - runs stop repeating exactly.
//
// Writing synchronously in WriteChar, which the UART calls on the emulation
// thread as the firmware transmits, closes both: there is no extra thread, and
// every byte of a step is in the socket before the step can end.
//
// The price is back-pressure. A bridge that stays connected but stops reading
// will eventually fill the socket and stall the emulation, where the stock
// terminal would queue without bound. A lock-stepped bridge drains every tick,
// and a stalled emulation is the honest outcome when nobody is listening.
//
// Inbound bytes (the bridge's shell commands) take the stock path through
// CallCharReceived. One client at a time; with none connected, output is
// dropped, as the stock terminal does with flushOnConnect off.
//
// Load with `include @Scripts/renode/SyncSocketTerminal.cs`, then
// `emulation CreateSyncSocketTerminal <port> "<name>"` and connect it with
// `connector Connect sysbus.usartN <name>` like any other terminal.
//
using System;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Threading;
using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Backends.Terminals
{
    public static class SyncSocketTerminalExtensions
    {
        public static void CreateSyncSocketTerminal(this Emulation emulation, int port, string name)
        {
            emulation.ExternalsManager.AddExternal(new SyncSocketTerminal(port), name);
        }
    }

    [Transient]
    public class SyncSocketTerminal : BackendTerminal, IDisposable
    {
        public SyncSocketTerminal(int port)
        {
            listener = new TcpListener(IPAddress.Loopback, port);
            listener.Start();
            acceptor = new Thread(AcceptLoop) { IsBackground = true, Name = "sync-terminal-" + port };
            acceptor.Start();
        }

        public override void WriteChar(byte value)
        {
            var current = Volatile.Read(ref stream);
            if(current == null)
            {
                return;
            }
            try
            {
                current.WriteByte(value);
            }
            catch(Exception e) when(e is IOException || e is ObjectDisposedException)
            {
                // The reader below notices the same disconnect and clears the
                // stream; until it does, later bytes land here and are dropped.
            }
        }

        public void Dispose()
        {
            disposed = true;
            listener.Stop();
            Volatile.Read(ref stream)?.Close();
        }

        private void AcceptLoop()
        {
            var buffer = new byte[256];
            while(!disposed)
            {
                TcpClient client;
                try
                {
                    client = listener.AcceptTcpClient();
                }
                catch(Exception e) when(e is SocketException || e is ObjectDisposedException)
                {
                    return;
                }
                client.NoDelay = true;
                var connected = client.GetStream();
                Volatile.Write(ref stream, connected);
                try
                {
                    int count;
                    while((count = connected.Read(buffer, 0, buffer.Length)) > 0)
                    {
                        for(var i = 0; i < count; i++)
                        {
                            CallCharReceived(buffer[i]);
                        }
                    }
                }
                catch(Exception e) when(e is IOException || e is ObjectDisposedException)
                {
                    if(!disposed)
                    {
                        Logger.Log(LogLevel.Info, "Sync terminal client disconnected: {0}", e.Message);
                    }
                }
                finally
                {
                    Volatile.Write(ref stream, null);
                    client.Close();
                }
            }
        }

        private volatile bool disposed;
        private NetworkStream stream;
        private readonly TcpListener listener;
        private readonly Thread acceptor;
    }
}
