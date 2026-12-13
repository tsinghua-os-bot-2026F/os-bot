using System;
using System.IO;
using System.ComponentModel;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using Microsoft.Win32.SafeHandles;

public static class CardIO
{
    const int Block = 1024 * 1024;
    const int Boot = Block;
    const int Root = 61 * Block;
    const int End = 161 * Block;
    const uint LockVolume = 0x90018, DismountVolume = 0x90020;
    const uint GetDeviceNumber = 0x2d1080, GetLength = 0x7405c;

    [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
    static extern SafeFileHandle CreateFile(string path, uint access, uint share, IntPtr sa, uint mode, uint flags, IntPtr tpl);
    [DllImport("kernel32.dll", SetLastError = true)]
    static extern bool DeviceIoControl(SafeFileHandle file, uint code, IntPtr input, int inSize, [Out] byte[] result, int size, out int count, IntPtr ov);
    [DllImport("kernel32.dll", SetLastError = true)]
    static extern bool ReadFile(SafeFileHandle file, IntPtr data, int length, out int count, IntPtr ov);
    [DllImport("kernel32.dll", SetLastError = true)]
    static extern bool WriteFile(SafeFileHandle file, IntPtr data, int length, out int count, IntPtr ov);
    [DllImport("kernel32.dll", SetLastError = true)]
    static extern bool SetFilePointerEx(SafeFileHandle file, long offset, out long position, int origin);
    [DllImport("kernel32.dll", SetLastError = true)]
    static extern bool FlushFileBuffers(SafeFileHandle file);

    static void Check(bool ok, string operation)
    {
        if (!ok) throw new IOException(operation + ": " + new Win32Exception(Marshal.GetLastWin32Error()).Message);
    }

    static byte[] Control(SafeFileHandle file, uint code, int size)
    {
        byte[] result = new byte[size];
        Check(DeviceIoControl(file, code, IntPtr.Zero, 0, result, size, out int count, IntPtr.Zero), "IOCTL " + code.ToString("X"));
        if (count != size) throw new IOException("Unexpected device response");
        return result;
    }

    static SafeFileHandle Open(string path, int disk, bool write, bool volume, long size)
    {
        var file = CreateFile(path, write ? 0xc0000000u : 0x80000000u, 3, IntPtr.Zero, 3, volume ? 0u : 0xa0000000u, IntPtr.Zero);
        Check(!file.IsInvalid, "Open " + path);
        try {
            byte[] id = Control(file, GetDeviceNumber, 12);
            if (BitConverter.ToUInt32(id, 0) != 7 || BitConverter.ToUInt32(id, 4) != disk ||
                (volume && BitConverter.ToUInt32(id, 8) != 1)) throw new IOException("Storage ID changed");
            if (volume) {
                Control(file, LockVolume, 0);
                Control(file, DismountVolume, 0);
            } else if (BitConverter.ToInt64(Control(file, GetLength, 8), 0) != size) {
                throw new IOException("Disk size changed");
            }
            return file;
        } catch { file.Dispose(); throw; }
    }

    public static SafeFileHandle Lock(int disk, string drive) => Open(@"\\.\" + drive, disk, true, true, 0);
    public static SafeFileHandle OpenDisk(int disk, long size, bool write) => Open(@"\\.\PhysicalDrive" + disk, disk, write, false, size);
    public static string Hash(byte[] data) => Convert.ToHexString(SHA256.HashData(data));

    public static void Validate(byte[] data)
    {
        if (data.Length != End || BitConverter.ToUInt16(data, 510) != 0xaa55 ||
            BitConverter.ToUInt32(data, 440) != 2143197215 || data[450] != 12 || data[466] != 131 ||
            BitConverter.ToUInt32(data, 454) != 2048 || BitConverter.ToUInt32(data, 458) != 122880 ||
            BitConverter.ToUInt32(data, 470) != 124928 || BitConverter.ToUInt32(data, 474) != 204800 ||
            BitConverter.ToUInt16(data, Boot + 510) != 0xaa55 || BitConverter.ToUInt16(data, Root + 1080) != 0xef53 ||
            Convert.ToHexString(data, Root + 1128, 16) != "58C9AE05A49E44CFA8A163719470BB11")
            throw new InvalidDataException("Not an AKA-00 card image");
    }

    public static void CheckPrefix(byte[] before, byte[] image)
    {
        if (!before.AsSpan(0, Boot).SequenceEqual(image.AsSpan(0, Boot))) throw new InvalidDataException("MBR mismatch");
    }

    public static void Read(SafeFileHandle disk, byte[] data) => Transfer(disk, data, 0, End, false);

    public static void WriteChanges(SafeFileHandle disk, byte[] before, byte[] image)
    {
        Validate(before);
        Validate(image);
        CheckPrefix(before, image);
        if (!before.AsSpan(Root).SequenceEqual(image.AsSpan(Root))) Transfer(disk, image, Root, End, true);
        if (!before.AsSpan(Boot, Root - Boot).SequenceEqual(image.AsSpan(Boot, Root - Boot)))
            Transfer(disk, image, Boot, Root, true);
    }

    static void Transfer(SafeFileHandle file, byte[] data, int start, int end, bool write)
    {
        if (data.Length != End || (write && start < Boot)) throw new InvalidDataException("Invalid range");
        Check(SetFilePointerEx(file, start, out long position, 0), "seek");
        if (position != start) throw new IOException("Wrong offset");
        IntPtr memory = Marshal.AllocHGlobal(Block + 4096);
        IntPtr aligned = new IntPtr((memory.ToInt64() + 4095L) & ~4095L);
        try {
            for (int offset = start; offset < end; offset += Block) {
                int count;
                if (write) {
                    Marshal.Copy(data, offset, aligned, Block);
                    Check(WriteFile(file, aligned, Block, out count, IntPtr.Zero), "write at " + offset);
                } else {
                    Check(ReadFile(file, aligned, Block, out count, IntPtr.Zero), "read at " + offset);
                    Marshal.Copy(aligned, data, offset, Block);
                }
                if (count != Block) throw new IOException("Incomplete I/O at " + offset);
            }
            if (write) Check(FlushFileBuffers(file), "flush");
        } finally { Marshal.FreeHGlobal(memory); }
    }
}
