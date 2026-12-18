#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>
#include <utility>
#include <chrono>
#include "../../include/HeldFxButtons.h"
#include "../../daisy-kick/effects/HeldFxEngine.h"
#include "../../daisy-kick/effects/KickBpfLfo.h"
using namespace heldfx;
static Engine engine;
struct Sender {
    bool ready=true;std::vector<std::pair<int,int>> sent;
    static bool Send(void* p,uint8_t cc,uint8_t value){auto& s=*static_cast<Sender*>(p);if(!s.ready)return false;s.sent.emplace_back(cc,value);return true;}
};
static void Block(Control& c,uint32_t sample,bool running=true,bool kick=false,bool quarter=false){
    engine.BeginBlock(c,sample/48,running,kick,quarter,300.f,16);
}
int main(){
    // Button ownership and retry are independent of UI pages or DSP.
    Sender sender;HeldFxButtons buttons;buttons.Begin(Sender::Send,&sender);buttons.Scope(1);buttons.Service(0);
    assert(sender.sent.back()==std::make_pair(int(SELECT),0));
    assert(buttons.Press(0));buttons.Service(1);assert(buttons.Selected()==1);
    buttons.Press(15);buttons.Service(2);assert(buttons.Selected()==16);
    buttons.Release(15);buttons.Service(3);assert(buttons.Selected()==1);
    buttons.Release(0);buttons.Service(4);assert(buttons.Selected()==0);
    buttons.Press(3);buttons.Scope(0);buttons.Service(5);
    assert(buttons.Selected()==0 && buttons.Release(3)); // swallowed on a different channel
    assert(!buttons.Press(0));buttons.Scope(2);
    sender.ready=false;buttons.Press(5);buttons.Service(6);buttons.Release(5);
    sender.ready=true;buttons.Service(7);assert(sender.sent.back()==std::make_pair(int(SELECT),0));
    for(int i=0;i<16;++i)buttons.Press(i);
    assert(buttons.Selected()==16&&buttons.Held()==65535);
    for(int i=15;i>=0;--i){buttons.Release(i);assert(buttons.Selected()==i);}
    buttons.Press(2);buttons.Service(10);auto count=sender.sent.size();buttons.Service(209);assert(sender.sent.size()==count);
    buttons.Service(210);assert(sender.sent.back()==std::make_pair(int(KEEPALIVE),127));
    buttons.Clear();assert(buttons.Release(2)&&buttons.Selected()==0);

    // Independent kick layers must survive either ordering with HAZARD.
    // (Whether key 9 also sets RATCHET is the Teensy's business; only the
    // BPF bit is asserted here.)
    buttons.Clear();buttons.Service(211);sender.sent.clear();
    buttons.Press(7);buttons.Press(8);buttons.Press(0);buttons.Service(212);
    bool hazardSelected=false,stacked=false;
    for(auto message:sender.sent){
        hazardSelected|=message==std::make_pair(int(SELECT),8);
        stacked|=message.first==LAYERS && (message.second&BPF_HELD);
    }
    assert(hazardSelected && stacked);
    buttons.Release(8);buttons.Service(213);
    int lastLayers=-1;for(auto message:sender.sent)if(message.first==LAYERS)lastLayers=message.second;
    assert(lastLayers>=0 && (lastLayers&BPF_HELD)); // key 1 still holds the BPF bit
    buttons.Clear();buttons.Service(214);

    // Pad 5 (key 4) is the EXT IN stutter: a layer bit, never a selected
    // effect, so it stacks with pad 9 and survives it in either order.
    sender.sent.clear();buttons.Press(4);buttons.Service(215);
    {int layersSent=-1,selectSent=-1;
     for(auto message:sender.sent){if(message.first==LAYERS)layersSent=message.second;if(message.first==SELECT)selectSent=message.second;}
     assert(layersSent==EXT_STUTTER && selectSent<=0 && buttons.Selected()==5);}
    buttons.Press(8);buttons.Service(216);
    {int layersSent=-1;for(auto message:sender.sent)if(message.first==LAYERS)layersSent=message.second;
     assert(layersSent==(EXT_STUTTER|BPF_HELD));}
    buttons.Release(4);buttons.Service(217);
    {int layersSent=-1;for(auto message:sender.sent)if(message.first==LAYERS)layersSent=message.second;
     assert(layersSent==BPF_HELD);}
    buttons.Clear();buttons.Service(218);
    {Control wire;wire.Handle(LAYERS,EXT_STUTTER|BPF_HELD,0);assert(uint8_t(wire.layerRequest)==(EXT_STUTTER|BPF_HELD));}

    // 15 shots per bar, exactly on 1/4 -> 1/8 -> 1/16 -> 1/32 boundaries.
    // Layer bits are driven directly; the Teensy need not send RATCHET.
    Control layers;engine.Reset();layers.Handle(LAYERS,RATCHET|BPF_HELD,0);
    const int expected[]={0,8,12,16,18,20,22,24,25,26,27,28,29,30,31};
    unsigned hits=0;
    for(unsigned n=0;n<57600;n+=2){
        if(n%9600==0)layers.Handle(KEEPALIVE,127,n/48);
        engine.BeginBlock(layers,n/48,true,n==0,n%14400==0,300.f,2);
        if(engine.ratchetTrigger){
            assert(hits<15 && std::abs(int(n)-expected[hits]*1800)<=4);++hits;
        }
        assert(engine.KickBpfEngaged());
    }
    assert(hits==15);
    layers.Handle(LAYERS,0,1200);engine.BeginBlock(layers,1200,true,false,false,300.f,2);
    assert(!engine.ratchetActive && !engine.ratchetTrigger && !engine.KickBpfEngaged());
    layers.Handle(LAYERS,RATCHET|BPF_HELD,1201);
    engine.BeginBlock(layers,1201,true,true,true,300.f,2);
    assert(engine.ratchetTrigger && engine.KickBpfEngaged());
    engine.BeginBlock(layers,2202,true,false,false,300.f,2);
    assert(!engine.ratchetActive && !engine.KickBpfEngaged()); // disconnected controller

    // Pad 13 BPF LFO: one triangle per bar (4 quarters) from the low end,
    // started on a kick/quarter while running, at once while stopped.
    {
        KickBpfLfo lfo;lfo.Reset();
        const float quarterSeconds=.3f;const unsigned quarter=14400;
        assert(!lfo.Advance(true,true,false,false,0,quarterSeconds,16,48000));
        assert(!lfo.active); // waits for a boundary
        // Start on a kick 1/4 beat before the next quarter edge.
        assert(lfo.Advance(true,true,true,false,.75f,quarterSeconds,16,48000));
        assert(lfo.hz==KickBpfLfo::LOW_HZ);
        float top=0;unsigned topAt=0,n=16,edge=quarter/4;
        for(;n<4*quarter;n+=16){
            const bool quarterEdge=n>=edge && n-edge<16; if(quarterEdge)edge+=quarter;
            lfo.Advance(true,true,false,quarterEdge,0,quarterSeconds*1.03f,16,48000); // 3% tempo error
            if(lfo.hz>top){top=lfo.hz;topAt=n;}
        }
        assert(top>3150.f && std::abs(int(topAt)-int(2*quarter))<=int(quarter*.03f));
        lfo.Advance(true,true,false,false,0,quarterSeconds,16,48000);
        assert(lfo.hz<KickBpfLfo::LOW_HZ*1.05f); // a full bar later: back at the bottom
        assert(!lfo.Advance(false,true,false,false,0,quarterSeconds,16,48000) && !lfo.active);
        assert(lfo.Advance(true,false,false,false,0,quarterSeconds,16,48000)); // stopped: at once
        printf("PASS: BPF LFO peak %.0f Hz at %u samples (half bar %u), re-anchored to quarter edges\n",top,topAt,2*quarter);
    }

    // No start before a quantization edge; cancel before edge never sounds.
    Control c;engine.Reset();c.Handle(SELECT,1,0);Block(c,0);
    for(int i=0;i<16;++i)assert(engine.Process(.1f)==.1f);
    assert(!engine.active&&engine.pending==1);
    c.Handle(SELECT,0,1);Block(c,48,true,true,true);engine.Process(.1f);assert(!engine.active);
    c.Handle(SELECT,5,2);Block(c,96,true,true);engine.Process(.1f);assert(engine.active==5);
    for(int i=0;i<1000;++i)engine.Process(.1f);
    c.Handle(SELECT,6,3);Block(c,144,true,false,true);
    for(int i=0;i<600;++i)engine.Process(.1f);
    assert(engine.active==6&&engine.faults==0);
    c.Handle(SELECT,0,20);Block(c,960);
    for(int i=0;i<400;++i)engine.Process(.1f);assert(engine.Process(.1f)==.1f);
    Block(c,1000,false);c.Handle(SELECT,8,21);Block(c,1008,false);engine.Process(0);assert(engine.active==8);
    Block(c,48000,false);for(int i=0;i<500;++i)engine.Process(0);assert(!engine.active); // lease expiry
    c.Handle(SELECT,1,1100);Block(c,52800,true,true);engine.Process(0);
    Block(c,52816,false);for(int i=0;i<500;++i)engine.Process(0);assert(!engine.active); // Stop
    engine.Reset();c.Handle(SELECT,1,1200);
    for(unsigned s=57600;s<57600+14500;s+=16){Block(c,s);for(int j=0;j<16;++j)engine.Process(0);}
    assert(engine.active==1); // missing clock fallback bounded to a quarter
    c.Handle(SELECT,127,1500);Block(c,72000,false);for(int i=0;i<500;++i)engine.Process(0);assert(!engine.active);

    // Every pad, endpoints of every macro, silence, transients and long held tails.
    Random source;source.Reset();
    for(unsigned pad=1;pad<=16;++pad){
        engine.Reset();c.Handle(SELECT,pad,0);double error=0,energy=0;float peak=0;
        auto begin=std::chrono::steady_clock::now();
        for(unsigned n=0;n<192000;n+=16){
            if(n%9600==0)c.Handle(KEEPALIVE,127,n/48);
            if(n%48000==0){unsigned section=n/48000;
                c.Handle(CHARACTER,section==0?0:127,n/48);
                c.Handle(MOTION,section&1?127:0,n/48);
                c.Handle(SIZE,section&1?0:127,n/48);
                c.Handle(MIX,127,n/48);
            }
            Block(c,n,true,n==0,n%14400==0);
            for(unsigned j=0;j<16;++j){
                unsigned t=n+j;float envelope=expf(-float(t%14400)/2500.f);
                float x=t>=144000?0.f:envelope*(.18f*sinf(t*.05f)+.08f*source.Bipolar());
                float y=engine.Process(x);
                assert(std::isfinite(y)&&fabsf(y)<=.951f);
                peak=fmaxf(peak,fabsf(y));error+=(y-x)*(y-x);energy+=y*y;
            }
        }
        assert(engine.faults==0 && (pad==1 || pad==9 || error>.01) && energy>.01);
        c.Handle(SELECT,0,4000);Block(c,192000);
        for(int i=0;i<600;++i)engine.Process(.123f);
        assert(engine.Process(.123f)==.123f);
        auto elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();
        printf("pad %2u %-6s peak %.4f delta %.2f host %.3fs / 4s audio\n",pad,Name((pad-1)%8),peak,error,elapsed);
    }
    // DECAY's leading transient is exactly the dry signal, then its tail degrades.
    engine.Reset();c.Handle(SELECT,7,0);c.Handle(CHARACTER,127,0);c.Handle(MIX,127,0);
    for(unsigned n=0;n<96000;n+=16){if(n%9600==0)c.Handle(KEEPALIVE,127,n/48);Block(c,n,false);for(int j=0;j<16;++j)engine.Process(0);}
    float input=.4f,first=engine.Process(input);assert(engine.analysis.transient&&first==input);
    for(int i=0;i<120;++i)assert(engine.Process(input)==input);
    float last=0;for(int i=0;i<2000;++i)last=engine.Process(.1f*sinf(i*.15f));assert(std::isfinite(last));
    // MIX=0, independent of mode or held status, is exact bypass after smoothing.
    c.Handle(MIX,0,2000);for(int i=0;i<48000;++i){if(i%16==0)Block(c,96000+i,false);engine.Process(.2f);}
    assert(fabsf(engine.Process(.2f)-.2f)<1e-6f);
    printf("PASS: held priority, retry/lease, quantization, cancellation, all 16 gestures, macro endpoints, exact release and DECAY transient; engine %zu bytes\n",sizeof(engine));
}
