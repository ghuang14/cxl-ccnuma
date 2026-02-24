-- Murphi model of the coherence protocol of PIPM as published (scheme pipm-base), written from sections 4.2 and 4.3 and Figure 9 of the paper (PIPM,
-- ASPLOS 2026), whose cases 1 to 6 are named at the rules. `make` checks it.
--
--   hosts     The local coherence directory of a host with the caches below it: M, S, I, ME, and the in-memory bit in local memory. I with the bit
--             set is I'. The protocol inside a host is not part of the model.
--   device    The directory with M, S, I, the in-memory bit in CXL memory, CXL memory, and the page's current host (global remapping table).
--   page      All lines belong to one page. Any host may be chosen for it at any time, and may revoke it at any time: this includes every
--             behaviour of the majority vote.
--   network   Messages may overtake each other. A channel holds one message of a class for each host and line; that this is enough is checked.
--   cores     Any load, store or eviction at any time. They may also stop at any time; then all work in flight has to finish.
--
-- What the paper leaves open is modelled so:
--   - The device handles one request for a line at a time, and waits until the requester has confirmed the data.
--   - A host that writes a line back waits for the device's acknowledgement, and answers requests for the line in the meantime. In case 1 the
--     system would deadlock otherwise.
--   - The owner clears its in-memory bit when it answers a request, before its own next access. If it did so later, it could take the line in ME
--     while another host has it.
--   - The device chooses a host again only after that host has removed its old remapping entry.

const
  HOSTS: 3;
  LINES: 1;
  VALS: 2;
  MAXSTEPS: 100;

type
  Host: scalarset(HOSTS);
  Line: scalarset(LINES);
  Val: scalarset(VALS);
  HState: enum { H_I, H_S, H_M, H_ME,    -- H_I with the bit set is I'
                 IS_D, IM_D,             -- waiting for data, to read or to write
                 WB_A, WB_X,             -- writeback to CXL memory: waiting for the acknowledgement; same, and the line was given away meanwhile
                 MG_A, MG_X,             -- the same for case 1, writeback to local memory
                 RV_A, RV_X };           -- the same for a revocation, local memory to CXL memory
  MapState: enum { P_NONE, P_MAPPED, P_DRAIN, P_UNMAP };
  Req: enum { Q_NONE, Q_GetS, Q_GetM, Q_PutM, Q_Migrate, Q_PutBack };
  Snp: enum { S_NONE, S_Shr, S_Inv };
  Rsp: enum { R_NONE, R_Gone, R_Data, R_DataKept };  -- no copy; data; data, and the host keeps the line in S
  Dat: enum { D_NONE, D_DataS, D_DataM, D_Ack };
  PMsg: enum { M_NONE, M_Map, M_UnmapAck };
  DState: enum { DI, DS, DM };
  Busy: enum { B_NONE, B_SNP, B_CMP };   -- waiting for answers of hosts; for the requester's confirmation
  HLine: record st: HState; data: Val; bit: boolean; lmem: Val; end;
  DLine: record st: DState; bit: boolean; owner: Host; shr: array [Host] of boolean; mem: Val;
                busy: Busy; req: Host; isM: boolean; pend: array [Host] of boolean; end;
  Chan: record q: Req; qv: Val; s: Snp; r: Rsp; rv: Val; d: Dat; dv: Val; cmp: boolean; end;

var
  H: array [Host] of array [Line] of HLine;
  D: array [Line] of DLine;
  C: array [Host] of array [Line] of Chan;
  map: array [Host] of MapState;         -- the page's entry in the local remapping table
  cur: Host;                             -- the page's current host in the global remapping table, undefined if none
  pm: array [Host] of PMsg;              -- device to host
  pu: array [Host] of boolean;           -- host to device: the revocation has finished
  latest: array [Line] of Val;           -- the value of the last store
  stopped: boolean;                      -- the cores have stopped
  steps: 0..MAXSTEPS;                    -- since then

-- ---------------------------------------------------------------------------------------------------------------------------------- helpers
function CanRead(st: HState): boolean; begin return st = H_S | st = H_M | st = H_ME; end;
function CanWrite(st: HState): boolean; begin return st = H_M | st = H_ME; end;

function Quiet(): boolean;  -- nothing is in flight
begin
  for l: Line do
    if D[l].busy != B_NONE then return false; end;
    for h: Host do
      if !(H[h][l].st = H_I | CanRead(H[h][l].st)) | C[h][l].q != Q_NONE | C[h][l].s != S_NONE | C[h][l].r != R_NONE | C[h][l].d != D_NONE | C[h][l].cmp then
        return false;
      end;
    end;
  end;
  for h: Host do
    if pm[h] != M_NONE | pu[h] | !(map[h] = P_NONE | map[h] = P_MAPPED) then return false; end;
  end;
  return true;
end;

procedure Step();  -- in every rule that is not a new demand of a core
begin
  if stopped then
    assert steps < MAXSTEPS "work in flight finishes in a bounded number of steps";
    steps := steps + 1;
  end;
end;

procedure SendReq(h: Host; l: Line; q: Req);
begin
  assert C[h][l].q = Q_NONE "request channel is free";
  C[h][l].q := q;
end;

procedure SendSnp(h: Host; l: Line; s: Snp);
begin
  assert C[h][l].s = S_NONE "snoop channel is free";
  C[h][l].s := s;
  D[l].pend[h] := true;
end;

procedure SendDat(h: Host; l: Line; d: Dat);
begin
  assert C[h][l].d = D_NONE "data channel is free";
  C[h][l].d := d;
  if d != D_Ack then C[h][l].dv := D[l].mem; end;
end;

procedure Confirm(h: Host; l: Line);
begin
  assert !C[h][l].cmp "confirmation channel is free";
  C[h][l].d := D_NONE;
  undefine C[h][l].dv;
  C[h][l].cmp := true;
end;

procedure ClearLine(h: Host; l: Line);  -- the cached copy is gone
begin
  H[h][l].st := H_I;
  undefine H[h][l].data;
end;

procedure ClearBit(h: Host; l: Line);   -- the copy in local memory is no longer the current one
begin
  H[h][l].bit := false;
  undefine H[h][l].lmem;
end;

procedure Grant(l: Line; exclusive: boolean);  -- the device answers the waiting request; CXL memory is up to date
begin
  if exclusive then
    D[l].st := DM;
    D[l].owner := D[l].req;
    for h: Host do D[l].shr[h] := false; end;
    SendDat(D[l].req, l, D_DataM);
  else
    D[l].st := DS;
    D[l].shr[D[l].req] := true;
    SendDat(D[l].req, l, D_DataS);
  end;
  D[l].busy := B_CMP;
end;

-- ---------------------------------------------------------------------------------------------------------------------------------- cores
ruleset h: Host; l: Line do
  rule "load miss"
    !stopped & H[h][l].st = H_I & !H[h][l].bit
  ==>
    SendReq(h, l, Q_GetS);
    H[h][l].st := IS_D;
  end;

  rule "store miss or upgrade"
    !stopped & ((H[h][l].st = H_I & !H[h][l].bit) | H[h][l].st = H_S)
  ==>
    SendReq(h, l, Q_GetM);
    H[h][l].st := IM_D;
    undefine H[h][l].data;
  end;

  rule "case 3: access to a line in local memory, I' to ME"  -- the device is not asked
    !stopped & H[h][l].st = H_I & H[h][l].bit
  ==>
    H[h][l].data := H[h][l].lmem;
    H[h][l].st := H_ME;
    undefine H[h][l].lmem;
  end;

  rule "evict a shared line"
    !stopped & H[h][l].st = H_S
  ==>
    ClearLine(h, l);
  end;

  rule "write a modified line back to CXL memory"
    !stopped & H[h][l].st = H_M & map[h] != P_MAPPED
  ==>
    SendReq(h, l, Q_PutM);
    C[h][l].qv := H[h][l].data;
    H[h][l].st := WB_A;
  end;

  rule "case 1: write a modified line back to local memory, M to I'"  -- the device only learns that the line has moved
    !stopped & H[h][l].st = H_M & map[h] = P_MAPPED
  ==>
    SendReq(h, l, Q_Migrate);
    H[h][l].st := MG_A;
  end;

  rule "case 4: evict a migrated line, ME to I'"  -- also in a revocation, which has to empty the cache first
    (!stopped | map[h] = P_DRAIN) & H[h][l].st = H_ME
  ==>
    H[h][l].lmem := H[h][l].data;
    ClearLine(h, l);
    Step();
  end;
end;

ruleset h: Host; l: Line; v: Val do
  rule "store hit"
    !stopped & CanWrite(H[h][l].st) & H[h][l].data != v
  ==>
    H[h][l].data := v;
    latest[l] := v;
  end;

  rule "host receives data to write, and the waiting store completes"
    C[h][l].d = D_DataM & H[h][l].st = IM_D
  ==>
    assert C[h][l].dv = latest[l] "a writer gets the last store";  -- a real store changes only a part of the line
    H[h][l].data := v;
    latest[l] := v;
    H[h][l].st := H_M;
    Confirm(h, l);
    Step();
  end;
end;

-- ---------------------------------------------------------------------------------------------------------------------------------- hosts
ruleset h: Host; l: Line do
  rule "host receives data to read"
    C[h][l].d = D_DataS | (C[h][l].d = D_DataM & H[h][l].st = IS_D)  -- case 2 hands out M for a read
  ==>
    assert H[h][l].st = IS_D "data was asked for";
    H[h][l].data := C[h][l].dv;
    if C[h][l].d = D_DataS then H[h][l].st := H_S; else H[h][l].st := H_M; end;
    Confirm(h, l);
    Step();
  end;

  rule "host receives an acknowledgement"
    C[h][l].d = D_Ack
  ==>
    switch H[h][l].st
      case MG_A:                       -- case 1 is complete
        H[h][l].lmem := H[h][l].data;
        H[h][l].bit := true;
        ClearLine(h, l);
      case RV_A:
        ClearBit(h, l);
        H[h][l].st := H_I;
      case WB_A, WB_X, MG_X, RV_X:
        ClearLine(h, l);
      else
        error "acknowledgement without a writeback";
    end;
    C[h][l].d := D_NONE;
    Step();
  end;

  rule "host receives a snoop"
    C[h][l].s != S_NONE
  ==>
    var shr: boolean;
    begin
    assert C[h][l].r = R_NONE "answer channel is free";
    shr := C[h][l].s = S_Shr;
    C[h][l].s := S_NONE;
    if (H[h][l].st = H_I & H[h][l].bit) | H[h][l].st = RV_A then  -- case 2: I' to I
      C[h][l].r := R_Data;
      C[h][l].rv := H[h][l].lmem;
      ClearBit(h, l);
      if H[h][l].st = RV_A then H[h][l].st := RV_X; end;
    else
      switch H[h][l].st
        case H_I, IS_D, IM_D, H_S:     -- H_I: evicted without a message; IS_D, IM_D: this host's own request is served later
          assert !shr "a shared copy is not asked for data";
          C[h][l].r := R_Gone;
          if H[h][l].st = H_S then ClearLine(h, l); end;
        case H_M, H_ME:
          C[h][l].rv := H[h][l].data;
          if H[h][l].st = H_ME then ClearBit(h, l); end;
          if shr then                  -- case 6: ME to S
            C[h][l].r := R_DataKept;
            H[h][l].st := H_S;
          else                         -- case 5: ME to I
            C[h][l].r := R_Data;
            ClearLine(h, l);
          end;
        case WB_A, MG_A:               -- the writeback lost the race
          C[h][l].r := R_Data;
          C[h][l].rv := H[h][l].data;
          undefine H[h][l].data;
          if H[h][l].st = WB_A then H[h][l].st := WB_X; else H[h][l].st := MG_X; end;
        else
          error "snoop to a host that has nothing";
      end;
    end;
    Step();
  end;

  rule "revocation: put a line back into CXL memory"
    map[h] = P_DRAIN & H[h][l].st = H_I & H[h][l].bit
  ==>
    SendReq(h, l, Q_PutBack);
    C[h][l].qv := H[h][l].lmem;
    H[h][l].st := RV_A;
    Step();
  end;
end;

ruleset h: Host do
  rule "host creates the local remapping entry"
    pm[h] = M_Map
  ==>
    assert map[h] = P_NONE "no old entry";
    map[h] := P_MAPPED;
    pm[h] := M_NONE;
    Step();
  end;

  rule "revocation starts"
    !stopped & map[h] = P_MAPPED
  ==>
    map[h] := P_DRAIN;
  end;

  rule "revocation: no migrated line is left"
    map[h] = P_DRAIN & forall l: Line do !H[h][l].bit & H[h][l].st != MG_A & H[h][l].st != MG_X & H[h][l].st != RV_A & H[h][l].st != RV_X end
  ==>
    map[h] := P_UNMAP;
    pu[h] := true;
    Step();
  end;

  rule "host removes the local remapping entry"
    pm[h] = M_UnmapAck
  ==>
    assert map[h] = P_UNMAP "revocation was under way";
    map[h] := P_NONE;
    pm[h] := M_NONE;
    Step();
  end;
end;

-- ---------------------------------------------------------------------------------------------------------------------------------- device
ruleset h: Host; l: Line do
  rule "device receives a read or write request"
    D[l].busy = B_NONE & (C[h][l].q = Q_GetS | C[h][l].q = Q_GetM)
  ==>
    var snp: Snp;
    begin
    D[l].req := h;
    D[l].isM := C[h][l].q = Q_GetM;
    if D[l].isM then snp := S_Inv; else snp := S_Shr; end;
    C[h][l].q := Q_NONE;
    switch D[l].st
      case DI:
        if D[l].bit then               -- I': the line is in the current host's local memory
          assert !isundefined(cur) "a migrated line has a current host";
          assert cur != h "the current host does not ask for its own line";
          SendSnp(cur, l, snp);
        end;
      case DS:
        if D[l].isM then
          for o: Host do
            if D[l].shr[o] & o != h then SendSnp(o, l, S_Inv); end;
          end;
        end;
      case DM:
        assert D[l].owner != h "the owner does not ask for its own line";
        SendSnp(D[l].owner, l, snp);
    end;
    if exists o: Host do D[l].pend[o] end then D[l].busy := B_SNP; else Grant(l, D[l].isM); end;
    Step();
  end;

  rule "device receives the answer to a snoop"
    C[h][l].r != R_NONE
  ==>
    var exclusive: boolean;
    begin
    assert D[l].busy = B_SNP & D[l].pend[h] "an answer was expected";
    D[l].pend[h] := false;
    exclusive := D[l].isM;
    if C[h][l].r != R_Gone then
      D[l].mem := C[h][l].rv;
      if D[l].bit & C[h][l].r = R_Data then exclusive := true; end;  -- case 2, I' to M also for a read; case 5: I' to M; case 6: I' to S
      D[l].bit := false;
      undefine D[l].owner;
      for o: Host do D[l].shr[o] := false; end;
      if C[h][l].r = R_DataKept then D[l].shr[h] := true; end;
    end;
    C[h][l].r := R_NONE;
    undefine C[h][l].rv;
    if forall o: Host do !D[l].pend[o] end then Grant(l, exclusive); end;
    Step();
  end;

  rule "device receives the requester's confirmation"
    C[h][l].cmp
  ==>
    assert D[l].busy = B_CMP & D[l].req = h "a confirmation was expected";
    C[h][l].cmp := false;
    D[l].busy := B_NONE;
    undefine D[l].req;
    D[l].isM := false;
    Step();
  end;

  rule "device receives a writeback"
    D[l].busy = B_NONE & C[h][l].q = Q_PutM
  ==>
    if D[l].st = DM & D[l].owner = h then  -- otherwise the line went to another host meanwhile
      D[l].mem := C[h][l].qv;
      D[l].st := DI;
      undefine D[l].owner;
    end;
    C[h][l].q := Q_NONE;
    undefine C[h][l].qv;
    SendDat(h, l, D_Ack);
    Step();
  end;

  rule "case 1: device learns that a line has moved, M to I'"
    D[l].busy = B_NONE & C[h][l].q = Q_Migrate
  ==>
    if D[l].st = DM & D[l].owner = h then
      assert !isundefined(cur) & cur = h "lines move only to the page's current host";
      D[l].bit := true;
      D[l].st := DI;
      undefine D[l].owner;
    end;
    C[h][l].q := Q_NONE;
    SendDat(h, l, D_Ack);
    Step();
  end;

  rule "revocation: device takes a line back"
    D[l].busy = B_NONE & C[h][l].q = Q_PutBack
  ==>
    if D[l].st = DI & D[l].bit then
      assert !isundefined(cur) & cur = h "only the current host puts lines back";
      D[l].mem := C[h][l].qv;
      D[l].bit := false;
    end;
    C[h][l].q := Q_NONE;
    undefine C[h][l].qv;
    SendDat(h, l, D_Ack);
    Step();
  end;
end;

ruleset h: Host do
  rule "device chooses the page's current host"
    !stopped & isundefined(cur) & pm[h] = M_NONE
  ==>
    cur := h;
    pm[h] := M_Map;
  end;

  rule "revocation: device clears the current host"  -- once the last answer from its local memory has arrived
    pu[h] & forall l: Line do !D[l].bit end
  ==>
    assert !isundefined(cur) & cur = h "the current host revokes";
    undefine cur;
    pu[h] := false;
    pm[h] := M_UnmapAck;
    Step();
  end;
end;

-- ---------------------------------------------------------------------------------------------------------------------------------- start and stop
rule "the cores stop" !stopped ==> stopped := true; end;
rule "the cores go on" stopped & Quiet() ==> stopped := false; steps := 0; end;

ruleset v: Val do
  startstate "all data in CXL memory"
    for l: Line do
      D[l].st := DI; D[l].bit := false; D[l].mem := v; D[l].busy := B_NONE; D[l].isM := false;
      latest[l] := v;
      for h: Host do
        D[l].shr[h] := false; D[l].pend[h] := false;
        H[h][l].st := H_I; H[h][l].bit := false;
        C[h][l].q := Q_NONE; C[h][l].s := S_NONE; C[h][l].r := R_NONE; C[h][l].d := D_NONE; C[h][l].cmp := false;
      end;
    end;
    for h: Host do map[h] := P_NONE; pm[h] := M_NONE; pu[h] := false; end;
    stopped := false;
    steps := 0;
  end;
end;

-- ---------------------------------------------------------------------------------------------------------------------------------- properties
-- With the first two, a protocol whose cores access memory in program order is sequentially consistent.
invariant "a writer excludes every other reader and writer"
  forall l: Line do forall a: Host do forall b: Host do
    a != b & CanWrite(H[a][l].st) -> !CanRead(H[b][l].st)
  end end end;

invariant "every readable copy holds the last store"
  forall l: Line do forall h: Host do
    CanRead(H[h][l].st) -> H[h][l].data = latest[l]
  end end;

invariant "M and S go with bit 0, ME with bit 1"
  forall l: Line do forall h: Host do
    ((H[h][l].st = H_M | H[h][l].st = H_S) -> !H[h][l].bit) & (H[h][l].st = H_ME -> H[h][l].bit)
  end end;

invariant "a line is in the local memory of one host at most"
  forall l: Line do forall a: Host do forall b: Host do
    a != b & H[a][l].bit -> !H[b][l].bit
  end end end;

invariant "with nothing in flight, the current host and the device agree on the lines in local memory"
  Quiet() -> forall l: Line do
    (D[l].bit -> D[l].st = DI & exists h: Host do H[h][l].bit end) &
    forall h: Host do H[h][l].bit -> D[l].bit & !isundefined(cur) & cur = h end
  end;

invariant "with nothing in flight, the last store is where the states say"
  Quiet() -> forall l: Line do
    (!D[l].bit & D[l].st != DM -> D[l].mem = latest[l]) &
    forall h: Host do H[h][l].bit & H[h][l].st = H_I -> H[h][l].lmem = latest[l] end
  end;

invariant "with nothing in flight, the device directory covers every cached copy"
  Quiet() -> forall l: Line do forall h: Host do
    (H[h][l].st = H_M -> D[l].st = DM & D[l].owner = h) & (H[h][l].st = H_S -> D[l].st = DS & D[l].shr[h]) & (H[h][l].st = H_ME -> D[l].bit)
  end end;
