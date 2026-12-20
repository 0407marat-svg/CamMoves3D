// Маленький mDNS-маячок (Bonjour) без сторонних библиотек: на Windows нет системного dns-sd,
// поэтому Unity сам отвечает на запросы mDNS, и телефон находит компьютер так же, как на Mac.
using System;
using System.Collections.Generic;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;

namespace CamMoves3D
{
    public class CmMdns
    {
        const int MPort = 5353;
        static readonly IPAddress Mcast = IPAddress.Parse("224.0.0.251");
        const ushort TA = 1, TPTR = 12, TTXT = 16, TSRV = 33, TANY = 255;

        readonly string service, instance, host;
        readonly int port;
        readonly IPAddress ip;
        Socket sock;
        volatile bool running;

        public CmMdns(string instanceName, string serviceType, int port, string ipStr, string hostName)
        {
            service = serviceType.TrimEnd('.') + ".local";
            instance = instanceName.Replace(".", " ") + "." + service;
            string h = (hostName ?? "pc").Split('.')[0].Replace(" ", "-");
            host = (h.Length > 0 ? h : "pc") + "-cm.local";
            this.port = port;
            ip = IPAddress.Parse(ipStr);
        }

        static void Name(List<byte> b, string n)
        {
            foreach (var part in n.TrimEnd('.').Split('.'))
            {
                var s = Encoding.UTF8.GetBytes(part);
                int len = Math.Min(63, s.Length);
                b.Add((byte)len);
                for (int i = 0; i < len; i++) b.Add(s[i]);
            }
            b.Add(0);
        }

        static void U16(List<byte> b, int v) { b.Add((byte)(v >> 8)); b.Add((byte)v); }
        static void U32(List<byte> b, long v) { b.Add((byte)(v >> 24)); b.Add((byte)(v >> 16)); b.Add((byte)(v >> 8)); b.Add((byte)v); }

        static void Rr(List<byte> b, string name, int type, int cls, long ttl, List<byte> rdata)
        {
            Name(b, name); U16(b, type); U16(b, cls); U32(b, ttl); U16(b, rdata.Count); b.AddRange(rdata);
        }

        byte[] Packet(int ttlScale = 1, int qid = 0, byte[] question = null, int qd = 0)
        {
            var b = new List<byte>();
            U16(b, qid); U16(b, 0x8400); U16(b, qd); U16(b, 5); U16(b, 0); U16(b, 0);
            if (question != null) b.AddRange(question);
            var r = new List<byte>(); Name(r, instance);
            Rr(b, service, TPTR, 1, 4500L * ttlScale, r);
            r = new List<byte>(); U16(r, 0); U16(r, 0); U16(r, port); Name(r, host);
            Rr(b, instance, TSRV, 0x8001, 120L * ttlScale, r);
            Rr(b, instance, TTXT, 0x8001, 4500L * ttlScale, new List<byte> { 0 });
            Rr(b, host, TA, 0x8001, 120L * ttlScale, new List<byte>(ip.GetAddressBytes()));
            r = new List<byte>(); Name(r, service);
            Rr(b, "_services._dns-sd._udp.local", TPTR, 1, 4500L * ttlScale, r);
            return b.ToArray();
        }

        static string ReadName(byte[] d, ref int off)
        {
            var labels = new List<string>();
            bool jumped = false; int end = off, p = off;
            for (int guard = 0; guard < 64 && p < d.Length; guard++)
            {
                int ln = d[p];
                if (ln == 0) { p++; break; }
                if ((ln & 0xC0) == 0xC0)
                {
                    if (p + 1 >= d.Length) break;
                    int ptr = ((ln & 0x3F) << 8) | d[p + 1];
                    if (!jumped) end = p + 2;
                    jumped = true; p = ptr; continue;
                }
                if (p + 1 + ln > d.Length) break;
                labels.Add(Encoding.UTF8.GetString(d, p + 1, ln));
                p += 1 + ln;
            }
            off = jumped ? end : p;
            return string.Join(".", labels).ToLowerInvariant();
        }

        bool Wanted(byte[] d, int n, out bool unicast)
        {
            unicast = false;
            if (n < 12) return false;
            int flags = (d[2] << 8) | d[3], qd = (d[4] << 8) | d[5];
            if ((flags & 0x8000) != 0) return false;
            var names = new HashSet<string> { service.ToLowerInvariant(), instance.ToLowerInvariant(), host.ToLowerInvariant(), "_services._dns-sd._udp.local" };
            int off = 12; bool hit = false;
            for (int i = 0; i < qd; i++)
            {
                string nm = ReadName(d, ref off);
                if (off + 4 > n) break;
                int qtype = (d[off] << 8) | d[off + 1], qclass = (d[off + 2] << 8) | d[off + 3];
                off += 4;
                if (names.Contains(nm) && (qtype == TA || qtype == TPTR || qtype == TTXT || qtype == TSRV || qtype == TANY))
                { hit = true; if ((qclass & 0x8000) != 0) unicast = true; }
            }
            return hit;
        }

        void Send(byte[] data, EndPoint to)
        {
            try { sock?.SendTo(data, to); } catch { }
        }

        void Loop()
        {
            var group = new IPEndPoint(Mcast, MPort);
            var buf = new byte[9000];
            DateTime next = DateTime.UtcNow; int left = 3;   // объявить себя трижды при старте
            while (running)
            {
                if (left > 0 && DateTime.UtcNow >= next) { Send(Packet(), group); left--; next = DateTime.UtcNow.AddSeconds(1); }
                EndPoint from = new IPEndPoint(IPAddress.Any, 0);
                int n;
                try { n = sock.ReceiveFrom(buf, ref from); }
                catch (SocketException e) { if (e.SocketErrorCode == SocketError.TimedOut) continue; if (!running) break; continue; }
                catch { break; }
                if (!Wanted(buf, n, out bool unicast)) continue;
                var src = (IPEndPoint)from;
                if (src.Port != MPort)   // «старый» одиночный запрос: отвечаем напрямую, с тем же номером и вопросом
                {
                    int qid = (buf[0] << 8) | buf[1], qd = (buf[4] << 8) | buf[5];
                    var q = new byte[n - 12]; Array.Copy(buf, 12, q, 0, n - 12);
                    Send(Packet(1, qid, q, qd), src);
                    continue;
                }
                Send(Packet(), group);
                if (unicast) Send(Packet(), src);
            }
        }

        public CmMdns Start()
        {
            var s = new Socket(AddressFamily.InterNetwork, SocketType.Dgram, ProtocolType.Udp);
            s.SetSocketOption(SocketOptionLevel.Socket, SocketOptionName.ReuseAddress, true);
            s.Bind(new IPEndPoint(IPAddress.Any, MPort));
            try { s.SetSocketOption(SocketOptionLevel.IP, SocketOptionName.AddMembership, new MulticastOption(Mcast, ip)); }
            catch { s.SetSocketOption(SocketOptionLevel.IP, SocketOptionName.AddMembership, new MulticastOption(Mcast, IPAddress.Any)); }
            try { s.SetSocketOption(SocketOptionLevel.IP, SocketOptionName.MulticastInterface, ip.GetAddressBytes()); } catch { }
            s.SetSocketOption(SocketOptionLevel.IP, SocketOptionName.MulticastTimeToLive, 255);
            s.ReceiveTimeout = 500;
            sock = s; running = true;
            new Thread(Loop) { IsBackground = true, Name = "CamMoves3D mDNS" }.Start();
            return this;
        }

        public void Stop()
        {
            if (!running) return;
            running = false;
            Send(Packet(0), new IPEndPoint(Mcast, MPort));   // «до свидания»: телефон сразу убирает компьютер из списка
            try { sock?.Close(); } catch { }
            sock = null;
        }
    }
}
