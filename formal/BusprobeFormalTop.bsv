package BusprobeFormalTop;

import RegIf::*;
import AxiDelay::*;
import SchedProbe::*;

interface BusprobeFormalIfc;
  (* always_ready, always_enabled *)
  method Action probeSample(Bool valid, Bit#(32) payload, Bool ready);
  (* always_ready *) method Bool     probeViolation;
  (* always_ready *) method Bit#(32) probeErrCount;

  method ActionValue#(Bit#(32)) readArchId;
  (* always_ready *) method Bool upReady;
endinterface

(* synthesize *)
module mkBusprobeFormalTop(BusprobeFormalIfc);
  SchedProbeIfc sp <- mkSchedProbe;
  AxiDelayIfc#(8, 32, 15, 16) inj <- mkAxiDelay(AxiDelayCfg { burstStall: False, stats: True });

  rule tie_inj_up;
    inj.up.req(False, unpack(0));
  endrule
  rule tie_inj_down;
    inj.down.ready(True);
    inj.down.resp(False, unpack(0));
  endrule

  method Action probeSample(Bool valid, Bit#(32) payload, Bool ready) =
    sp.sample(valid, payload, ready);
  method Bool     probeViolation = sp.violation;
  method Bit#(32) probeErrCount  = sp.errCount;

  method ActionValue#(Bit#(32)) readArchId;
    let r <- inj.regs.access(RegReq { addr: 8'hF4, write: False, wdata: 0, wstrb: 4'hF });
    return r.rdata;
  endmethod
  method Bool upReady = inj.up.ready;
endmodule

endpackage
