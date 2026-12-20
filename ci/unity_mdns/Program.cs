// Проверка маячка mDNS из плагина Unity отдельно от Unity: поднимаем, спрашиваем, ждём ответ с портом.
using System;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using CamMoves3D;

static class P
{
    static string LocalIp()
    {
        try { using var s = new Socket(AddressFamily.InterNetwork, SocketType.Dgram, 0); s.Connect("8.8.8.8", 80); return ((IPEndPoint)s.LocalEndPoint).Address.ToString(); }
        catch { return "127.0.0.1"; }
    }

    static byte[] Ask(string dest)
    {
        var q = new System.Collections.Generic.List<byte> { 0x12, 0x34, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0 };
        foreach (var part in "_phonecam._udp.local".Split('.')) { q.Add((byte)part.Length); q.AddRange(System.Text.Encoding.ASCII.GetBytes(part)); }
        q.AddRange(new byte[] { 0, 0, 12, 0, 1 });
        using var u = new UdpClient(AddressFamily.InterNetwork);
        u.Client.ReceiveTimeout = 2000;
        try { u.Send(q.ToArray(), q.Count, new IPEndPoint(IPAddress.Parse(dest), 5353)); IPEndPoint from = null; return u.Receive(ref from); }
        catch { return null; }
    }

    static bool Has(byte[] hay, byte[] needle)
    {
        for (int i = 0; i + needle.Length <= hay.Length; i++) if (hay.Skip(i).Take(needle.Length).SequenceEqual(needle)) return true;
        return false;
    }

    static int Main()
    {
        string ip = LocalIp();
        Console.WriteLine("ip: " + ip + " os: " + Environment.OSVersion);
        var m = new CmMdns("CamMoves3D Unity CI", "_phonecam._udp", 9578, ip, Dns.GetHostName()).Start();
        System.Threading.Thread.Sleep(1000);
        byte[] got = null;
        foreach (var d in new[] { "224.0.0.251", ip, "127.0.0.1" }) { got = Ask(d); if (got != null) { Console.WriteLine("answered via " + d); break; } }
        m.Stop();
        bool ok = got != null && Has(got, System.Text.Encoding.ASCII.GetBytes("CamMoves3D Unity CI")) && Has(got, new byte[] { 9578 >> 8, 9578 & 255 })
                  && Has(got, IPAddress.Parse(ip).GetAddressBytes());
        Console.WriteLine(ok ? "ALL OK" : "FAILED");
        return ok ? 0 : 1;
    }
}
