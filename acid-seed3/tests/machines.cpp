// The three machines on the Engine: Open303 acid, Hoover, Screech.
//
// Each synth channel (MIDI 12, 13, 14) plays the machine its CC119 chose
// (0 Acid, 64 Screech, 127 Hoover). Checked through Engine::Midi and
// Engine::TickOutput, as the firmware calls them:
//
//   1. An acid-only session is bit-identical whether or not the other
//      machines were selected on other channels and sent their knobs: a
//      machine nobody plays is not run.
//   2. The Hoover and the Screech sound on their channels at the note's
//      pitch, at a level beside the acid's, and stop: the Hoover after its
//      release, the Screech on its own.
//   3. After they stop, the output is the acid path again, bit for bit.
//   4. Everything at once, every knob and effect up: finite and at or
//      under the 0.9 ceiling.
//   5. Changing a channel's machine releases the note it held on the old
//      one; two channels on one machine share its voice.
//   6. The RAT on the Hoover and the Screech starts from the clean voice:
//      the bottom of the knob changes almost nothing, and no setting
//      flattens the voice to a third of its peak or adds more than 5 dB.
//   7. Erosion (CC85) works on both, is an exact bypass at zero, and
//      returns to that bypass when turned back down.
//   8. Skitter (CC87) gates all three machines on the MIDI clock, does
//      nothing without a running clock, and leaves no trace once it is
//      switched off.
//
//   c++ -O2 -std=c++14 tests/machines.cpp vendor/open303/*.cpp -o /tmp/machines && /tmp/machines
#include "../dsp/Engine.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using synth::Engine;
static const uint8_t ACID=0xb, HOOVER=0xc, SCREECH=0xd; // channel nibbles: MIDI 12, 13, 14
static void Message(Engine& e,uint8_t status,uint8_t a,uint8_t b){e.Midi(status);e.Midi(a);e.Midi(b);}
static void Cc(Engine& e,uint8_t channel,uint8_t cc,uint8_t value){Message(e,0xb0|channel,cc,value);}
static void On(Engine& e,uint8_t channel,uint8_t note,uint8_t velocity=100){Message(e,0x90|channel,note,velocity);}
static void Off(Engine& e,uint8_t channel,uint8_t note){Message(e,0x80|channel,note,0);}
// Every Engine uses the one shared Open303 voice, so only one can be alive:
// a session is rendered to the end and deleted before the next starts.
static Engine* Fresh(){
    synth::Open303Acid::VoicePointer()=nullptr; // rebuild the shared voice: identical start state
    auto* e=new Engine();e->Init();return e;
}
static void Render(Engine& e,unsigned count,std::vector<float>& out){
    for(unsigned i=0;i<count;++i){float l,r;e.TickOutput(l,r);assert(std::isfinite(l));assert(r==0.f);out.push_back(l);}
}
static float Peak(const std::vector<float>& x,size_t a,size_t b){float p=0;for(size_t i=a;i<b&&i<x.size();++i)p=fmaxf(p,fabsf(x[i]));return p;}
static double Rms(const std::vector<float>& x,size_t a,size_t b){double s=0;for(size_t i=a;i<b;++i)s+=double(x[i])*x[i];return sqrt(s/double(b-a));}
static double Db(double ratio){return 20.*log10(ratio+1e-30);}
// Amplitude of one frequency in x[a..b).
static double Tone(const std::vector<float>& x,size_t a,size_t b,double hz){
    double re=0,im=0;
    for(size_t i=a;i<b;++i){
        const double w=.5-.5*cos(2*M_PI*double(i-a)/double(b-a));
        re+=w*x[i]*cos(2*M_PI*hz*i/48000.);im+=w*x[i]*sin(2*M_PI*hz*i/48000.);
    }
    return 4.*sqrt(re*re+im*im)/double(b-a);
}
static double NoteHz(int note){return 440.*pow(2.,(note-69)/12.);}

// An acid line on MIDI 12 against a 120 BPM clock.
static void AcidLine(Engine& e,unsigned ticks,std::vector<float>& out,unsigned firstTick=0){
    for(unsigned t=firstTick;t<firstTick+ticks;++t){
        if(t%6==0)On(e,ACID,uint8_t(33+(t*7)%24),t%12==0?127:90);
        if(t%6==4)Off(e,ACID,uint8_t(33+((t-4)*7)%24));
        e.Midi(0xf8);
        Render(e,1000,out);
    }
}

int main(){
    // ---- 1. A machine nobody plays changes nothing ----
    {
        std::vector<float> x,y;
        Engine* a=Fresh();
        Cc(*a,ACID,21,110);Cc(*a,ACID,22,100);Cc(*a,ACID,24,127);a->Midi(0xfa);
        AcidLine(*a,96,x);delete a;
        Engine* b=Fresh();
        Cc(*b,ACID,21,110);Cc(*b,ACID,22,100);Cc(*b,ACID,24,127);b->Midi(0xfa);
        Cc(*b,HOOVER,119,127);Cc(*b,SCREECH,119,64);
        for(uint8_t cc=70;cc<=78;++cc)Cc(*b,HOOVER,cc,uint8_t(20+cc));
        for(uint8_t cc=90;cc<=97;++cc)Cc(*b,SCREECH,cc,uint8_t(cc-60));
        Cc(*b,HOOVER,29,127);Cc(*b,SCREECH,29,127); // their slide flags are not the acid's
        AcidLine(*b,96,y);
        assert(x.size()==y.size()&&memcmp(x.data(),y.data(),x.size()*sizeof(float))==0);
        assert(!b->HooverRunning()&&!b->ScreechRunning());
        assert(Peak(x,0,x.size())>.05f);
        delete b;
        puts("PASS: acid-only output is bit-identical with the Hoover and Screech selected elsewhere and never played");
    }

    // The acid's own level, for comparison: an accented, resonant line.
    double acidRms;
    {
        Engine* e=Fresh();Cc(*e,ACID,21,110);Cc(*e,ACID,22,110);Cc(*e,ACID,24,127);e->Midi(0xfa);
        std::vector<float> x;AcidLine(*e,96,x);acidRms=Rms(x,24000,x.size());delete e;
    }

    // ---- 2. Hoover: sounds at the note, beside the acid's level, and stops ----
    {
        Engine* e=Fresh();Cc(*e,HOOVER,119,127);e->Midi(0xfa);
        std::vector<float> x;Render(*e,4800,x);
        assert(Peak(x,0,x.size())==0.f); // the acid is silent until played
        const int note=45; // A2, 110 Hz
        On(*e,HOOVER,note);Render(*e,96000,x);
        const size_t s=4800+48000,t=4800+96000;   // settled second second
        const double hz=NoteHz(note);
        const double at=Tone(x,s,t,hz),sub=Tone(x,s,t,hz*.5),off=fmax(Tone(x,s,t,hz*1.26),Tone(x,s,t,hz/1.26));
        const double rms=Rms(x,s,t);
        printf("  hoover A2: rms %.3f (%.1f dB re the acid line), tone at f %.3f, at f/2 %.3f, 4 semitones off %.4f\n",
               rms,Db(rms/acidRms),at,sub,off);
        assert(e->HooverRunning());
        assert(Db(rms/acidRms)>-8.&&Db(rms/acidRms)<8.);
        assert(fmax(at,sub)>10.*off);
        Off(*e,HOOVER,note);
        std::vector<float> tail;Render(*e,48000,tail);
        assert(!e->HooverRunning()&&e->hoover.note==-1);
        assert(Peak(tail,24000,tail.size())==0.f);
        delete e;
        puts("PASS: Hoover plays its note on its channel and is silent and idle after release");
    }

    // ---- 2b. Screech: sounds, and each of its six styles ends on its own ----
    {
        for(uint8_t style=0;style<6;++style){
            Engine* e=Fresh();Cc(*e,SCREECH,119,64);Cc(*e,SCREECH,97,style);e->Midi(0xfa);
            std::vector<float> x;
            On(*e,SCREECH,57);Render(*e,24000,x);   // held: the shot still ends at its own length
            const double rms=Rms(x,480,12000);
            assert(e->screech.note==57);
            Render(*e,96000,x);
            printf("  screech style %u: rms %.3f (%.1f dB re the acid line), peak %.3f\n",style,rms,Db(rms/acidRms),Peak(x,0,x.size()));
            assert(Db(rms/acidRms)>-6.&&Db(rms/acidRms)<12.);
            assert(!e->ScreechRunning()&&Peak(x,x.size()-24000,x.size())==0.f);
            delete e;
        }
        puts("PASS: Screech plays on its channel in all six styles and ends on its own");
    }

    // ---- 3. After the other machines stop, the acid path is exact again ----
    {
        std::vector<float> x,y;
        Engine* a=Fresh();
        Cc(*a,ACID,21,110);Cc(*a,ACID,24,127);a->Midi(0xfa);
        AcidLine(*a,144,x);delete a;
        Engine* b=Fresh();
        Cc(*b,ACID,21,110);Cc(*b,ACID,24,127);b->Midi(0xfa);
        Cc(*b,HOOVER,119,127);Cc(*b,SCREECH,119,64);
        On(*b,HOOVER,40,127);On(*b,SCREECH,64,127);
        AcidLine(*b,24,y);
        Off(*b,HOOVER,40);Off(*b,SCREECH,64);
        AcidLine(*b,120,y,24);
        assert(memcmp(x.data(),y.data(),24000*sizeof(float))!=0); // they were heard
        assert(!b->HooverRunning()&&!b->ScreechRunning()&&b->ceiling.gain==1.f);
        const size_t from=x.size()-48000;
        assert(x.size()==y.size()&&memcmp(x.data()+from,y.data()+from,48000*sizeof(float))==0);
        delete b;
        puts("PASS: once the Hoover and Screech have stopped, the acid output is bit-identical again");
    }

    // ---- 4. Everything at once, everything up ----
    {
        Engine* e=Fresh();
        Cc(*e,HOOVER,119,127);Cc(*e,SCREECH,119,64);
        for(uint8_t cc=20;cc<=24;++cc)Cc(*e,ACID,cc,127);Cc(*e,ACID,28,127);
        for(uint8_t cc=70;cc<=75;++cc)Cc(*e,HOOVER,cc,127);Cc(*e,HOOVER,76,127);Cc(*e,HOOVER,78,127);
        for(uint8_t cc=90;cc<=96;++cc)Cc(*e,SCREECH,cc,127);
        Cc(*e,ACID,80,127);Cc(*e,ACID,109,1);Cc(*e,ACID,86,64);Cc(*e,ACID,81,127);Cc(*e,ACID,83,127);Cc(*e,ACID,82,30);
        e->Midi(0xfa);
        std::vector<float> x;
        for(unsigned t=0;t<96*4;++t){
            if(t%6==0){On(*e,ACID,uint8_t(33+(t*7)%36),127);On(*e,SCREECH,uint8_t(50+(t*5)%30),127);}
            if(t%12==0)On(*e,HOOVER,uint8_t(36+(t/12)%24),127);
            if(t%12==10)Off(*e,HOOVER,uint8_t(36+(t/12)%24));
            if(t%6==4)Off(*e,ACID,uint8_t(33+((t-4)*7)%36));
            if(t%96==48)Cc(*e,SCREECH,97,uint8_t((t/96)%6));
            e->Midi(0xf8);
            Render(*e,1000,x);
        }
        const float peak=Peak(x,0,x.size());
        printf("  all three machines, every knob and effect at maximum: peak %.4f\n",peak);
        assert(peak<=synth::PeakCeiling::LEVEL+1e-6f&&peak>.3f);
        delete e;
        puts("PASS: all machines and effects together stay finite and under the ceiling");
    }

    // ---- 5. Machine changes and sharing ----
    {
        Engine* e=Fresh();Cc(*e,HOOVER,119,127);
        std::vector<float> x;
        On(*e,HOOVER,45);Render(*e,9600,x);
        assert(e->hoover.note==45&&e->machine[1]==1);
        Cc(*e,HOOVER,119,0);                 // MIDI 13 becomes an acid row mid-note
        assert(e->hoover.note==-1&&e->machine[1]==0);
        On(*e,HOOVER,45);                    // now an acid note
        assert(e->acid.currentNote==45&&e->hoover.note==-1);
        Off(*e,HOOVER,45);assert(e->acid.currentNote==-1);
        Cc(*e,HOOVER,119,64);On(*e,HOOVER,60);
        assert(e->machine[1]==2&&e->screech.note==60);
        // Two channels on the Hoover share its one voice: the newer note plays.
        Cc(*e,HOOVER,119,127);Cc(*e,SCREECH,119,127);
        assert(e->screech.note==-1);         // the screech note was released with the change
        On(*e,HOOVER,40);On(*e,SCREECH,52);
        assert(e->hoover.note==52);
        Off(*e,HOOVER,40);assert(e->hoover.note==52); // the older channel's note-off does not cut it
        Off(*e,SCREECH,52);assert(e->hoover.note==-1);
        // Stop silences everything.
        On(*e,HOOVER,40);On(*e,ACID,36);e->Midi(0xfc);
        assert(e->hoover.note==-1&&e->acid.currentNote==-1);
        Render(*e,48000,x);
        assert(Peak(x,x.size()-9600,x.size())<1e-4f);
        delete e;
        puts("PASS: changing a channel's machine releases its note; channels on one machine share the voice; Stop silences all");
    }

    // One machine alone on MIDI 13: notes for three seconds, the last two kept.
    auto Solo=[](bool screech,uint8_t rat,uint8_t erosion,Engine** keep=nullptr){
        Engine* e=Fresh();
        Cc(*e,HOOVER,119,screech?64:127);Cc(*e,HOOVER,86,64);Cc(*e,HOOVER,81,rat);Cc(*e,HOOVER,85,erosion);
        std::vector<float> x;
        for(int n=0;n<6;++n){On(*e,HOOVER,57,110);Render(*e,21600,x);Off(*e,HOOVER,57);Render(*e,2400,x);}
        if(keep)*keep=e;else delete e;
        return std::vector<float>(x.begin()+48000,x.end());
    };

    // ---- 6. RAT on the Hoover and the Screech ----
    for(int screech=0;screech<2;++screech){
        const char* name=screech?"screech":"hoover";
        const std::vector<float> dry=Solo(screech,0,0);
        const double dryRms=Rms(dry,0,dry.size());const float dryPeak=Peak(dry,0,dry.size());
        printf("  %s RAT: clean rms %.3f peak %.3f;",name,dryRms,dryPeak);
        for(uint8_t amount:{1,4,8,16,32,64,127}){
            const std::vector<float> wet=Solo(screech,amount,0);
            const double change=Db(Rms(wet,0,wet.size())/dryRms);const float peak=Peak(wet,0,wet.size());
            printf(" %u: %+.1f dB peak %.3f;",amount,change,peak);
            if(amount<=8){
                // The bottom of the knob: still the clean voice, to within half a dB.
                assert(fabs(change)<.5&&peak>.9f*dryPeak&&peak<1.1f*dryPeak);
            }
            assert(change>-3.&&change<5.);   // the knob is not a volume control
            assert(peak>.5f*dryPeak);        // never flattened to a third of the clean peak
            assert(peak<1.5f*dryPeak);
            if(amount>=32){                  // and it does distort
                double difference=0;for(size_t i=0;i<dry.size();++i)difference+=double(wet[i]-dry[i])*(wet[i]-dry[i]);
                assert(sqrt(difference/dry.size())>.2*dryRms);
            }
        }
        printf("\n");
    }
    puts("PASS: the RAT fades in from the clean Hoover and Screech and holds their level");

    // ---- 7. Erosion ----
    for(int screech=0;screech<2;++screech){
        const std::vector<float> dry=Solo(screech,0,0);
        const double dryRms=Rms(dry,0,dry.size());
        for(uint8_t amount:{40,127}){
            Engine* e=nullptr;
            const std::vector<float> wet=Solo(screech,0,amount,&e);
            double difference=0;for(size_t i=0;i<dry.size();++i)difference+=double(wet[i]-dry[i])*(wet[i]-dry[i]);
            const double changed=Db(sqrt(difference/dry.size())/dryRms);
            printf("  %s erosion %u: differs from clean by %.1f dB re the clean level, level %+.1f dB\n",
                   screech?"screech":"hoover",amount,changed,Db(Rms(wet,0,wet.size())/dryRms));
            assert(changed>(amount==127?-6.:-30.));
            assert(e->fx.ErosionRunning());
            // Back to zero: fades out and returns to the exact bypass.
            Cc(*e,HOOVER,85,0);std::vector<float> rest;Render(*e,48000,rest);
            assert(!e->fx.ErosionRunning()&&e->fx.erosionAmount==0.f);
            delete e;
        }
    }
    {
        static synth::Open303Fx fx; // exact bypass at zero: the stage is not executed
        for(float v:{.25f,-.7f,1e-3f})assert(fx.Process(v,1000.f)==v);
        assert(!fx.ErosionRunning()&&fx.erosionWrite==0);
    }
    puts("PASS: erosion changes the Hoover and the Screech, and is an exact bypass at zero");

    // ---- 8. Skitter ----
    // A held note on one machine, MIDI clock at 120 BPM (a tick every 1000
    // samples). skitter: 0 never sent, 1..4 the mode, switched off at 4 s.
    auto Skittered=[&](int which,uint8_t mode,bool clockRuns){
        Engine* e=Fresh();
        const uint8_t channel=which==0?ACID:HOOVER;
        Cc(*e,channel,119,which==0?0:which==1?127:64);
        Cc(*e,ACID,24,127);Cc(*e,ACID,23,0);                 // acid: long decay, no envelope sweep
        if(mode)Cc(*e,channel,softsynth::SKITTER,mode);
        if(clockRuns)e->Midi(0xfa);
        std::vector<float> x;
        for(unsigned tick=0;tick<288;++tick){                // 6 s
            if(tick%48==0){if(tick)Off(*e,channel,45);On(*e,channel,45,120);}   // a new note every half bar
            if(tick==192&&mode)Cc(*e,channel,softsynth::SKITTER,0);
            if(clockRuns)e->Midi(0xf8);
            Render(*e,1000,x);
        }
        delete e;
        return x;
    };
    for(int which=0;which<3;++which){
        const char* name=which==0?"acid":which==1?"hoover":"screech";
        const std::vector<float> dry=Skittered(which,0,true);
        for(uint8_t mode:{1,3}){
            const std::vector<float> wet=Skittered(which,mode,true);
            // 5 ms windows between 1 s and 4 s, where the clean voice is sounding
            double lowest=1e9,highest=0;unsigned windows=0,shut=0;
            for(size_t a=48000;a+240<=192000;a+=240){
                const double d=Rms(dry,a,a+240);
                if(d<.01)continue;
                const double ratio=Rms(wet,a,a+240)/d;
                lowest=fmin(lowest,ratio);highest=fmax(highest,ratio);++windows;if(ratio<.1)++shut;
            }
            printf("  %s skitter mode %u: gate from %.3f to %.3f of the clean level, shut in %u of %u windows\n",
                   name,mode,lowest,highest,shut,windows);
            assert(windows>100);
            assert(lowest<.02&&highest>.9&&highest<1.05);    // it closes fully and opens fully
            assert(shut>windows/20&&shut<windows*19/20);     // and does both for a real share of the time
            // Switched off at 4 s: by 5 s the output is the clean session again, bit for bit.
            assert(!memcmp(&wet[240000],&dry[240000],48000*sizeof(float)));
        }
        // No running clock: skitter on changes nothing at all.
        const std::vector<float> still=Skittered(which,0,false),stillOn=Skittered(which,1,false);
        size_t same=0;while(same<192000&&still[same]==stillOn[same])++same;
        assert(same==192000);
    }
    puts("PASS: skitter gates all three machines on the clock and leaves no trace when off or unclocked");
    return 0;
}
