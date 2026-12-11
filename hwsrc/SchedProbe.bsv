package SchedProbe;

// XR-SCHED-001 dynamic protocol checker: valid asserted while !ready must hold steady until handshake.
interface SchedProbeIfc;
  (* always_ready, always_enabled *)
  method Action sample(Bool valid, Bit#(32) payload, Bool ready);
  (* always_ready *) method Bool     violation;
  (* always_ready *) method Bit#(32) errCount;
  method Action clear;
endinterface

module mkSchedProbe(SchedProbeIfc);
  Reg#(Bool)     stalled <- mkReg(False);
  Reg#(Bit#(32)) heldPay <- mkReg(0);
  Reg#(Bool)     viol    <- mkReg(False);
  Reg#(Bit#(32)) cnt     <- mkReg(0);
  PulseWire      clrPw   <- mkPulseWire;

  method Action sample(Bool valid, Bit#(32) payload, Bool ready);
    if (clrPw) begin
      viol    <= False;
      cnt     <= 0;
      stalled <= False;
    end else begin
      if (stalled && (!valid || payload != heldPay)) begin
        viol <= True;
        cnt  <= cnt + 1;
      end
      stalled <= valid && !ready;
      heldPay <= payload;
    end
  endmethod

  method Bool     violation = viol;
  method Bit#(32) errCount  = cnt;

  method Action clear;
    clrPw.send;
  endmethod
endmodule

endpackage
