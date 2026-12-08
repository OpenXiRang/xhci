package Xhci;

import Vector::*;
import ConfigReg::*;
import RegIf::*;
import XhciRegs::*;

typedef struct {
  Bool dma;
} XhciCfg;

interface XhciIfc#(numeric type aw, numeric type dw, numeric type ports);
  interface RegIf#(aw, dw)      regs;
  interface RegManager#(32, 32) dma;
  (* always_ready *) method Bool irq;
endinterface

typedef enum { XhIdle, XhRdTrb, XhWrEvt } XhDmaSt deriving (Bits, Eq);

module mkXhci#(XhciCfg cfg)(XhciIfc#(aw, dw, ports))
    provisos (Mul#(TDiv#(dw, 8), 8, dw), Add#(_a, 9, aw),
              Add#(_w0, 1, dw), Add#(_w1, 32, dw),
              Add#(_i0, TLog#(TAdd#(ports, 1)), 9));

  XhciRegsIfc#(aw, dw, ports) r <- mkXhciRegs(XhciRegsCfg { dma: cfg.dma });

  Integer nPorts = valueOf(ports);

  Vector#(ports, Reg#(Bit#(32))) portSt <- replicateM(mkConfigReg(32'h0000_02A1)); // CCS=1, PLS=0, PP=1
  Reg#(Bit#(8))  nextSlotR <- mkConfigReg(1);
  Reg#(Bit#(32)) evtTrbR   <- mkConfigReg(0);
  Reg#(Bit#(32)) usbstsR[2] <- mkCReg(2, 0);
  Reg#(Bit#(32)) dmaCntR   <- mkConfigReg(0);

  Reg#(Bool)     dbPend[2] <- mkCReg(2, False);
  Reg#(Bit#(32)) dbVal[2]  <- mkCReg(2, 0);
  Reg#(Bool)     rstPend[2] <- mkCReg(2, False);
  Reg#(Bool)     prtPend[2] <- mkCReg(2, False);
  Reg#(Bit#(TLog#(TAdd#(ports, 1)))) prtIdx[2] <- mkCReg(2, 0);
  Reg#(Bit#(32)) prtVal[2]  <- mkCReg(2, 0);

  Wire#(Bool)            dmaRdy  <- mkDWire(False);
  Wire#(Bool)            dmaRspV <- mkDWire(False);
  Wire#(RegRsp#(32))     dmaRspX <- mkDWire(unpack(0));
  Reg#(XhDmaSt)          dmaSt   <- mkConfigReg(XhIdle);
  Reg#(Bool)             dmaBusy <- mkConfigReg(False);
  Reg#(Bool)             dmaSent <- mkConfigReg(False);
  Reg#(RegReq#(32, 32))  dmaReq  <- mkConfigReg(unpack(0));
  Reg#(Bit#(32))         dmaResR <- mkConfigReg(0);

  Vector#(ports, Bit#(32)) portView;
  for (Integer i = 0; i < nPorts; i = i + 1)
    portView[i] = portSt[i];

  Bit#(32) liveSts = { usbstsR[0][31:1], pack(r.usbcmd_rs == 1'b0) };

  (* no_implicit_conditions, fire_when_enabled *)
  rule drive_regs;
    Bit#(8) np8 = fromInteger(nPorts);
    Bit#(16) np16 = fromInteger(nPorts);
    r.arch_id_in(32'h0600_0059);
    r.cap_in({ 15'b0, pack(cfg.dma), np16 });
    r.version_in(32'h0001_0000);
    r.cap_hciver_in(32'h0120_0020);
    r.hcsparams1_in({ np8, 16'h0000, 8'd16 });
    r.usbsts_in(liveSts);
    r.evt_trb0_in(evtTrbR);
    r.portsc_in(portView);
    r.dma_cnt_in(cfg.dma ? dmaCntR : 0);
  endrule

  function Bit#(32) evalTrb(Bit#(32) trb, Bit#(8) nxSlot);
    Bit#(6) ty = trb[15:10];
    Bit#(8) sl = trb[31:24];
    if (ty == 6'd11) return { 8'h01, 16'h0000, nxSlot };       // Enable Slot -> CC=SUCCESS
    else if (ty == 6'd12) return { 8'h01, 16'h0000, sl };      // Address Device -> CC=SUCCESS
    else if (ty == 6'd9)  return 32'h0100_0000;                // No-Op -> CC=SUCCESS
    else return 32'h0500_0000;                                 // TRB Error
  endfunction

  rule step_core;
    Bit#(32) setSts = 0;
    if (rstPend[0]) begin
      rstPend[0] <= False;
      if (r.usbcmd_hcrst == 1'b1) begin
        nextSlotR <= 1;
        evtTrbR   <= 0;
        for (Integer i = 0; i < nPorts; i = i + 1) portSt[i] <= 32'h0000_02A1;
        if (dmaSt != XhIdle && !dmaBusy) dmaSt <= XhIdle;
      end
    end else begin
      if (prtPend[0]) begin
        prtPend[0] <= False;
        for (Integer i = 0; i < nPorts; i = i + 1) begin
          if (prtIdx[0] == fromInteger(i)) begin
            Bit#(32) nxP = portSt[i];
            if (prtVal[0][21] == 1'b1) nxP = nxP & ~32'h0020_0000;
            if (prtVal[0][4] == 1'b1) begin
              nxP = nxP | 32'h0020_0002; // PED=1, PRC=1
              setSts = setSts | 32'h0000_0010; // PCD
            end
            portSt[i] <= nxP;
          end
        end
      end

      if (dbPend[0] && r.usbcmd_rs == 1'b1) begin
        dbPend[0] <= False;
        if (cfg.dma && dbVal[0] == 0 && r.crcr != 0 && dmaSt == XhIdle && !dmaBusy) begin
          dmaReq  <= RegReq { addr: r.crcr, write: False, wdata: 0, wstrb: 4'hF };
          dmaBusy <= True;
          dmaSent <= False;
          dmaSt   <= XhRdTrb;
        end else begin
          Bit#(32) res = evalTrb(r.cmd_trb, nextSlotR);
          if (r.cmd_trb[15:10] == 6'd11) nextSlotR <= nextSlotR + 1;
          evtTrbR <= res;
          setSts  = setSts | 32'h0000_0008; // EINT
        end
      end else if (cfg.dma && !dmaBusy && dmaSt == XhWrEvt) begin
        dmaReq  <= RegReq { addr: r.crcr + 16, write: True, wdata: dmaResR, wstrb: 4'hF };
        dmaBusy <= True;
        dmaSent <= False;
      end else if (cfg.dma && dmaBusy && dmaRspV) begin
        dmaBusy <= False;
        dmaSent <= False;
        if (dmaSt == XhRdTrb) begin
          Bit#(32) trb = dmaRspX.rdata;
          Bit#(32) res = evalTrb(trb, nextSlotR);
          if (trb[15:10] == 6'd11) nextSlotR <= nextSlotR + 1;
          dmaResR <= res;
          evtTrbR <= res;
          dmaSt   <= XhWrEvt;
        end else begin
          dmaCntR <= dmaCntR + 1;
          setSts  = setSts | 32'h0000_0008;
          dmaSt   <= XhIdle;
        end
      end
    end

    if (setSts != 0) usbstsR[0] <= usbstsR[0] | setSts;
  endrule

  rule dma_ack (cfg.dma && dmaBusy && !dmaSent && dmaRdy && !dmaRspV);
    dmaSent <= True;
  endrule

  rule catch_sw;
    if (r.usbsts_clr_wr) usbstsR[1] <= usbstsR[1] & ~r.usbsts_clr_wr_val;
    if (r.usbcmd_hcrst_wr) rstPend[1] <= True;
    if (r.doorbell_wr) begin dbPend[1] <= True; dbVal[1] <= r.doorbell_wr_val; end
    if (r.port_ctl_wr) begin prtPend[1] <= True; prtIdx[1] <= r.port_ctl_wr_i; prtVal[1] <= r.port_ctl_wr_val; end
  endrule

  interface regs = r.regs;
  interface RegManager dma;
    method Bool valid = cfg.dma && dmaBusy && !dmaSent;
    method RegReq#(32, 32) req = dmaReq;
    method Action ready(Bool v); dmaRdy._write(v); endmethod
    method Action resp(Bool v, RegRsp#(32) x);
      dmaRspV._write(v);
      dmaRspX._write(x);
    endmethod
  endinterface
  method Bool irq = (r.usbcmd_inte == 1'b1) && ((usbstsR[0] & 32'h18) != 0);
endmodule

endpackage
