from pathlib import Path

out = Path(".build-tools")
bsp = Path("vendor/sg200x-bsp")
uvc = (bsp / "src/usb/class/uvc.rs").read_text(encoding="utf-8")
start = uvc.index("struct CapturingPacket<")
end = uvc.index("/// 全局开关", start)
snippet = uvc[uvc.index("struct CapturingPacket<",start):end]
func = snippet[snippet.index("fn process_packet_capturing"):]
definition = snippet[:snippet.index("fn process_packet(", 1)]
(out / "uvc-capture-under-test.rs").write_text(definition + func, encoding="utf-8")
# Include the real header parser, state transitions and continuity bookkeeping
# in the r2 build. Only the USB DMA and HFNUM hardware are replaced by mocks.
(out / "uvc-r2-under-test.rs").write_text(uvc[uvc.index("fn parse_uvc_packet("):end], encoding="utf-8")

decoder = (bsp / "src/jpu/decoder.rs").read_text(encoding="utf-8")
start = decoder.index('        if !cfg!(feature = "jpu-frame-buffer-reuse")')
end = decoder.index("        dcache_invalidate_range(self.frame_buf.addr, frame_size);", start)
(out / "jpu-allocation-under-test.rs").write_text("{\n" + decoder[start:end] + "}\n", encoding="utf-8")
