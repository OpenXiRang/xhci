"""xhci behavior testbench: verifies PORTSC PR->PED/PRC, PIO Enable/Address Slot, and optional CRCR TRB DMA."""
import json
import pathlib
import sys

out = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()
out.mkdir(parents=True, exist_ok=True)
cfg = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
label = cfg.get("label", "")
k = cfg.get("knobs") or {}
ports = int(k.get("ports", 2))
dma_en = bool(k.get("dma", False))

txt = f'''package Xhci{label}Tb;

import ConfigReg::*;
import RegFile::*;
import RegIf::*;
import Xhci::*;

(* synthesize *)
module mkXhci{label}Tb(Empty);
  XhciIfc#(9, 32, {ports}) dut <- mkXhci(XhciCfg {{ dma: {str(dma_en).title()} }});
  RegFile#(Bit#(6), Bit#(32)) ram <- mkRegFileFull();
  Reg#(Bit#(16)) cyc <- mkConfigReg(0);
  Reg#(Bool) bad <- mkReg(False);

  rule tick;
    cyc <= cyc + 1;
    if (cyc > 1000) begin $display("TIMEOUT"); $finish(1); end
  endrule

  rule dma_ram;
    let req = dut.dma.req;
    Bit#(6) idx = truncate(req.addr >> 2);
    Bit#(32) old = ram.sub(idx);
    Bool doInit = (cyc >= 1 && cyc <= 2);
    Bit#(6) ia = idx;
    Bit#(32) iv = req.wdata;
    case (cyc)
      1: begin ia = 6'h08; iv = (32'd11 << 10); end // Enable Slot TRB @ 0x20
      2: begin ia = 6'h0C; iv = 32'h0; end
    endcase
    if (doInit || (dut.dma.valid && req.write)) ram.upd(ia, iv);
    dut.dma.ready(!doInit && dut.dma.valid);
    dut.dma.resp(!doInit && dut.dma.valid, RegRsp {{ rdata: old, err: False }});
  endrule

  rule step (cyc >= 4 && cyc[1:0] == 0);
    Bool failNow = False;
    case (cyc >> 2)
      1: begin
        let x <- dut.regs.access(RegReq {{ addr: 9'h1F4, write: False, wdata: 0, wstrb: 4'hF }});
        if (x.rdata != 32'h0600_0059) begin $display("FAIL arch_id=%08h", x.rdata); failNow = True; end
      end
      2: begin
        let _ <- dut.regs.access(RegReq {{ addr: 9'h020, write: True, wdata: 32'h5, wstrb: 4'hF }}); // R/S + INTE
      end
      3: begin
        let _ <- dut.regs.access(RegReq {{ addr: 9'h0A0, write: True, wdata: 32'h10, wstrb: 4'hF }}); // Port0 Reset
      end
      5: begin
        let p <- dut.regs.access(RegReq {{ addr: 9'h080, write: False, wdata: 0, wstrb: 4'hF }});
        if (p.rdata[1] != 1'b1 || !dut.irq) begin $display("FAIL PORTSC0=%08h irq=%0d", p.rdata, dut.irq); failNow = True; end
      end
      6: begin
        let _ <- dut.regs.access(RegReq {{ addr: 9'h028, write: True, wdata: 32'h18, wstrb: 4'hF }}); // Clear PCD
      end
      7: begin
        if (dut.irq) begin $display("FAIL usbsts_clr"); failNow = True; end
        let _ <- dut.regs.access(RegReq {{ addr: 9'h038, write: True, wdata: {0x20 if dma_en else 0}, wstrb: 4'hF }});
      end
      8: begin
        let _ <- dut.regs.access(RegReq {{ addr: 9'h040, write: True, wdata: (32'd11 << 10), wstrb: 4'hF }}); // Enable Slot TRB
      end
      9: begin
        let _ <- dut.regs.access(RegReq {{ addr: 9'h060, write: True, wdata: 32'h0, wstrb: 4'hF }}); // Host Doorbell
      end
      15: begin
        let e <- dut.regs.access(RegReq {{ addr: 9'h050, write: False, wdata: 0, wstrb: 4'hF }});
        if (e.rdata[31:24] != 8'h01 || !dut.irq) begin $display("FAIL evt_trb0=%08h", e.rdata); failNow = True; end
        Bit#(32) dmEvt = ram.sub(6'h0C);
        if ({str(dma_en).title()} && dmEvt[31:24] != 8'h01) begin $display("FAIL dma evt_trb=%08h", dmEvt); failNow = True; end
        if (bad || failNow) $finish(1);
        $display("PASS xhci");
        $finish(0);
      end
    endcase
    if (failNow) bad <= True;
  endrule
endmodule
endpackage
'''
(out / f"Xhci{label}Tb.bsv").write_text(txt, encoding="utf-8")
