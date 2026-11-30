/* SPDX-License-Identifier: MIT */
/* Real VM, ring and execbuf code over two software register peers. */
#include "XnuMemoryFixture.h"
#include "NativeAdrenoSubmit.h"
#include <cstdio>
#include <cstring>
#include <vector>
#define CHECK(x) do {if(!(x)){std::fprintf(stderr,"line %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
#define SMMU_BYTES 0x40000
#define CB 0x22000
extern "C" volatile uint64_t native_adreno_hang_job[9];
#include "NativeAdrenoDiag.h"
extern "C" volatile uint32_t native_adreno_unstick[15];
/* Stand-in for the pacing rows NativeAdrenoPublish.cpp owns (not linked here). */
static NativeAdrenoPacing pacing_fixture[8];
IOReturn NativeAdrenoQueryCpu4K(NativeAdrenoCpuState *out)
{CHECK(out);*out={};return kIOReturnSuccess;}
IOReturn NativeAdrenoMaintainOwnedPages(void *mapping,size_t bytes,NativeAdrenoCacheOperation op)
{
    CHECK(mapping && bytes && !(((uintptr_t)mapping|bytes)&4095));
    CHECK(op==NativeAdrenoClean || op==NativeAdrenoCleanInvalidate || op==NativeAdrenoInvalidate);
    ++fixture.cache_calls;
    return fixture.cache_calls==fixture.cache_fail_call?kIOReturnIOError:kIOReturnSuccess;
}
/* SMMUv2 register peer. */
static uint32_t mmio[SMMU_BYTES/4];
static struct {unsigned calls,fail_call,after;} mf;
static ArmSmmu4KIo smmuio;
static ArmSmmu4KStreamState streams;
static ArmSmmu4KStream routes[2]={{2,0},{4,1}};
static ArmSmmu4KStreamResult route_result;
static ArmSmmu4KContextConfig context;
static ArmSmmu4KContextImage context_image;
static int mevent(void){return ++mf.calls==mf.fail_call;}
static int mread32(void *c,size_t at,uint32_t *v)
{CHECK(c==&mf && at%4==0 && at<=SMMU_BYTES-4);if(mevent())return 1;*v=mmio[at/4];return 0;}
static int mread64(void *c,size_t at,uint64_t *v)
{CHECK(c==&mf && at%8==0 && at<=SMMU_BYTES-8);if(mevent())return 1;std::memcpy(v,mmio+at/4,8);return 0;}
static int mwrite32(void *c,size_t at,uint32_t v)
{CHECK(c==&mf && at%4==0 && at<=SMMU_BYTES-4);int f=mevent();if(f && !mf.after)return 1;mmio[at/4]=v;return f;}
static int mwrite64(void *c,size_t at,uint64_t v)
{CHECK(c==&mf && at%8==0 && at<=SMMU_BYTES-8);int f=mevent();if(f && !mf.after)return 1;std::memcpy(mmio+at/4,&v,8);return f;}
static int mbarrier(void *c){CHECK(c==&mf);return mevent();}
/* CP register peer. */
struct CpPeer {
    std::vector<uint32_t> regs;
    std::vector<uint32_t> writes;
    unsigned publish=0,acquire=0,barriers=0,fail_publish=0,fail_acquire=0,fail_barrier=0;
    CpPeer():regs(0x10000,0){}
};
static CpPeer cp;
static uint64_t clock_us=0;
static int cwrite(void *c,uint32_t reg,uint32_t v)
{CHECK(c==&cp && reg<cp.regs.size());cp.regs[reg]=v;cp.writes.push_back(reg);return 0;}
static int cread(void *c,uint32_t reg,uint32_t *v)
{CHECK(c==&cp && v && reg<cp.regs.size());*v=cp.regs[reg];return 0;}
static int cbarrier(void *c){CHECK(c==&cp);++cp.barriers;return cp.barriers==cp.fail_barrier;}
static int cpublish(void *c,const volatile uint32_t *w,size_t bytes)
{CHECK(c==&cp && w && (bytes==32768 || bytes==4096));++cp.publish;return cp.publish==cp.fail_publish;}
static int cacquire(void *c,volatile uint32_t *w,size_t bytes)
{CHECK(c==&cp && w && bytes==4096);++cp.acquire;return cp.acquire==cp.fail_acquire;}
static uint64_t cnow(void *c){CHECK(c==&cp);return clock_us;}
static int cidle(void *c){CHECK(c==&cp);clock_us+=1000;return 0;}
struct Path {
    NativeAdrenoTablePages tables;
    NativeAdrenoMemory object;
    ArmSmmu4KLiveArena arena;
    ArmSmmu4KLiveState state{};
    ArmSmmu4KLiveVisibility visibility;
    NativeAdrenoVm vm;
    NativeAdrenoRing ring;
    NativeAdrenoSubmit submit;
    uint64_t handle=0;
};
static uint32_t ringmem[8192],fencemem[1024];
static std::vector<uint64_t> dram_reads;
static NativeAdrenoRingIo ringio{&cp,cwrite,cread,cbarrier,nullptr,nullptr};
static NativeAdrenoRingCache ringcache{&cp,cpublish,cacquire};
static NativeAdrenoRingClock ringclock{&cp,cnow,cidle};
static void smmuReset(void)
{
    std::memset(mmio,0,sizeof(mmio));mf={};streams=(ArmSmmu4KStreamState){};
    smmuio=(ArmSmmu4KIo){&mf,SMMU_BYTES,mread32,mread64,mwrite32,mwrite64,mbarrier};
    mmio[0x20/4]=(1u<<30)|(1u<<27)|(4u<<9)|8;
    mmio[0x24/4]=0x40000010;mmio[0x28/4]=0x1433;mmio[0]=0x436;
    for(unsigned i=0;i<8;++i)mmio[(0xc00+4*i)/4]=0x20000;
    mmio[0x800/4]=1u<<31|9;mmio[0xc00/4]=3;
}
static int exposed(Path &p,bool write_combined=false)
{
    smmuReset();cp=CpPeer{};clock_us=0;
    std::memset(ringmem,0xef,sizeof(ringmem));std::memset(fencemem,0,sizeof(fencemem));
    if(NativeAdrenoPrepareSmmuMemory(&p.tables,32,40,0x800000,65536,0,16,&p.arena,&p.state,&p.visibility))
        return kIOReturnBadArgument;
    context=(ArmSmmu4KContextConfig){.lower=&p.arena.config,.lower_tables=&p.state.tables,
        .id0=mmio[0x20/4],.id2=mmio[0x28/4],.asid=1,.coherent_walk=1,
        .stall_on_fault=0,.continue_after_fault=1};
    ArmSmmu4KContextConfig actual=context;
    CHECK(ArmSmmu4KEncodeContext(&actual,&context_image)==ArmSmmu4KSuccess);
    mmio[0x1008/4]=context_image.cbar;mmio[0x1808/4]=context_image.cba2r;
    mmio[CB/4]=context_image.sctlr;mmio[(CB+0x10)/4]=context_image.tcr2;mmio[(CB+0x30)/4]=context_image.tcr;
    std::memcpy(mmio+(CB+0x20)/4,&context_image.ttbr0,8);
    std::memcpy(mmio+(CB+0x28)/4,&context_image.ttbr1,8);
    mmio[(CB+0x38)/4]=context_image.mair0;
    if(ArmSmmu4KAttachStreams(&smmuio,&streams,routes,2,2,&context,&route_result))return kIOReturnBadArgument;
    NativeAdrenoVmRegion lower={&p.tables,&p.arena,&p.state};
    if(p.vm.attach(&smmuio,&context,&streams,&lower,nullptr,32,1000))return kIOReturnBadArgument;
    if(p.object.allocate(8192,40,false,8192))return kIOReturnNoMemory;
    if(write_combined && p.object.makeWriteCombined())return kIOReturnNoMemory;
    if(p.vm.map(&p.object,0,0x800000,3,0,2,&p.handle))return kIOReturnBadArgument;
    if(p.ring.attach(&ringio,&ringcache,ringmem,sizeof(ringmem),0x100000,fencemem,sizeof(fencemem),0x108000))
        return kIOReturnBadArgument;
    return p.submit.attach(&p.vm,&p.ring);
}
void NativeAdrenoNotePhase(unsigned,size_t) {}
int main()
{
    /* One validated indirect-buffer submission with exact ring bytes. */
    {
        Path p;CHECK(exposed(p)==kIOReturnSuccess);
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};
        uint32_t fence=0;
        /* Before the ring: clean+invalidate of the one mapped BO and a coherence sample of the IB's first word; no TLBIALL (a map fills only
         * invalid leaves and an unmap drops its own pages). */
        static_cast<volatile uint32_t *>(p.object.mapping())[0]=0x70970001u;
        const unsigned cache_calls=fixture.cache_calls;
        mmio[(CB+0x618)/4]=0xffffffffu;
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==1);
        CHECK(fixture.cache_calls==cache_calls+1 && mmio[(CB+0x618)/4]==0xffffffffu);
        CHECK(native_adreno_coherence[0]==1 && native_adreno_coherence[1]==0x70970001u &&
            native_adreno_coherence[2]==~0u && native_adreno_coherence[3]==~0u);   /* no board DRAM reader installed */
        CHECK(cp.writes.back()==0x0807 && cp.regs[0x0807]==11+4+31);
        CHECK((ringmem[11]>>16&0x7fu)==0x3f && (ringmem[11]&0x3fffu)==3);
        CHECK(ringmem[12]==0x800000 && ringmem[13]==0 && ringmem[14]==1024);
        CHECK(p.object.deviceReferences()==2); /* mapping + job */
        CHECK(p.submit.outstanding()==1 && p.submit.stats().references_held==1);
        CHECK(p.submit.detach()==kIOReturnBusy);
        uint32_t observed=0;
        CHECK(p.ring.wait(1,&ringclock,1000,&observed)==NativeAdrenoRingFenceTimeout);
        CHECK(p.submit.wait(1,&ringclock,1000)==kIOReturnTimeout && p.submit.stats().timeouts==1);
        fencemem[1]=1;
        CHECK(p.submit.wait(1,&ringclock,1000)==kIOReturnSuccess);
        CHECK(p.submit.outstanding()==0 && p.submit.stats().completed==1);
        CHECK(p.object.deviceReferences()==1 && p.submit.stats().references_retired==1);
        CHECK(p.submit.wait(1,&ringclock,1000)==kIOReturnSuccess); /* retired job: the ring says the CP passed it */
        CHECK(p.submit.wait(2,&ringclock,1000)==kIOReturnBadArgument); /* never submitted */
        /* The coherence sample runs on every 64th submission only (the first was sampled above). */
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==2 && native_adreno_coherence[0]==1);
        fencemem[1]=2;
        CHECK(p.submit.wait(2,&ringclock,1000)==kIOReturnSuccess);
        CHECK(p.submit.detach()==kIOReturnSuccess);
    }
    /* int-100: a write-combined BO is not maintained while the IB audit finds no dirty line; a dirty line or a failed audit ends the
     * trust, and that submission already maintains every BO through its physical pages. */
    {
        Path p;CHECK(exposed(p,true)==kIOReturnSuccess);
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};
        static std::vector<uint64_t> audited;static uint32_t dirty_lines,fail;
        audited.clear();dirty_lines=0;fail=0;
        native_adreno_line_audit=[](uint64_t physical,size_t bytes,uint32_t *dirty,uint32_t *stale) {
            audited.push_back(physical);audited.push_back(bytes);
            if(fail)return 1;
            *dirty+=dirty_lines;*stale+=1;return 0;};
        const uint32_t submissions=native_adreno_wc_audit[0],lines=native_adreno_wc_audit[1];
        const unsigned physical=fixture.physical_calls,owned=fixture.cache_calls;
        uint32_t fence=0;
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==1);
        CHECK(audited.size()==2 && audited[0]==p.object.spans()[0].physical && audited[1]==4096);
        CHECK(native_adreno_wc_audit[0]==submissions+1 && native_adreno_wc_audit[1]==lines+64 && native_adreno_wc_distrusted==0);
        CHECK(fixture.physical_calls==physical && fixture.cache_calls==owned && p.vm.writeCombinedTrusted());   /* no maintenance */
        fencemem[1]=1;CHECK(p.submit.wait(1,&ringclock,1000)==kIOReturnSuccess);
        dirty_lines=2;
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==2);
        CHECK(!p.vm.writeCombinedTrusted() && native_adreno_wc_distrusted);
        CHECK(fixture.physical_calls>physical);   /* this submission maintained the write-combined BO */
        const size_t calls=audited.size();
        fencemem[1]=2;CHECK(p.submit.wait(2,&ringclock,1000)==kIOReturnSuccess);
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && audited.size()==calls);   /* no audit once distrusted */
        fencemem[1]=3;CHECK(p.submit.wait(3,&ringclock,1000)==kIOReturnSuccess);
        CHECK(p.submit.detach()==kIOReturnSuccess);
    }
    /* The audit compares only the first 16 submissions after attach; the re-assertion runs at each. */
    {
        Path p;CHECK(exposed(p,true)==kIOReturnSuccess);
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};
        static unsigned calls;calls=0;
        native_adreno_line_audit=[](uint64_t,size_t,uint32_t *,uint32_t *stale) {++calls;*stale+=0;return 0;};
        const uint32_t submissions=native_adreno_wc_audit[0];
        for(uint32_t n=1;n<=24;++n) {
            uint32_t fence=0;
            CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==n);
            fencemem[1]=n;CHECK(p.submit.wait(n,&ringclock,1000)==kIOReturnSuccess);
        }
        CHECK(calls==16 && native_adreno_wc_audit[0]==submissions+16 && p.vm.writeCombinedTrusted());
        native_adreno_line_audit=nullptr;
        CHECK(p.submit.detach()==kIOReturnSuccess);
    }
    {
        Path p;CHECK(exposed(p,true)==kIOReturnSuccess);
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};
        native_adreno_line_audit=[](uint64_t,size_t,uint32_t *,uint32_t *) {return 1;};
        uint32_t fence=0;
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==1);
        CHECK(!p.vm.writeCombinedTrusted() && native_adreno_wc_audit[4]==kIOReturnIOError);
        native_adreno_line_audit=nullptr;native_adreno_wc_distrusted=0;
        fencemem[1]=1;CHECK(p.submit.wait(1,&ringclock,1000)==kIOReturnSuccess);
        CHECK(p.submit.detach()==kIOReturnSuccess);
    }
    /* Refusals precede references, ring bytes and WPTR updates. */
    {
        Path p;CHECK(exposed(p)==kIOReturnSuccess);
        const uint32_t wptr=cp.regs[0x0807];
        uint32_t fence=0;
        CHECK(p.submit.submit(nullptr,1,0,&fence)==kIOReturnBadArgument);
        NativeAdrenoSubmitBuffer zero[1]={{p.handle,0x800000,0}};
        CHECK(p.submit.submit(zero,1,0,&fence)==kIOReturnBadArgument);
        NativeAdrenoSubmitBuffer unaligned[1]={{p.handle,0x800000,4098}};
        CHECK(p.submit.submit(unaligned,1,0,&fence)==kIOReturnBadArgument);
        NativeAdrenoSubmitBuffer wrong[1]={{p.handle,0x802000,4096}};
        CHECK(p.submit.submit(wrong,1,0,&fence)==kIOReturnBadArgument);
        NativeAdrenoSubmitBuffer overrun[1]={{p.handle,0x800000,8192+4}};
        CHECK(p.submit.submit(overrun,1,0,&fence)==kIOReturnBadArgument);
        NativeAdrenoSubmitBuffer unknown[1]={{p.handle+7,0x800000,4096}};
        CHECK(p.submit.submit(unknown,1,0,&fence)==kIOReturnBadArgument);
        NativeAdrenoSubmitBuffer many[NativeAdrenoSubmitMaxBuffers+1];
        for(auto &b:many)b={p.handle,0x800000,4096};
        CHECK(p.submit.submit(many,NativeAdrenoSubmitMaxBuffers+1,0,&fence)==kIOReturnBadArgument);
        CHECK(p.object.deviceReferences()==1 && cp.regs[0x0807]==wptr && p.submit.outstanding()==0);
        /* Duplicate buffers share one device reference. */
        NativeAdrenoSubmitBuffer twice[2]={{p.handle,0x800000,4096},{p.handle,0x800000,4096}};
        CHECK(p.submit.submit(twice,2,0,&fence)==kIOReturnSuccess);
        CHECK(p.object.deviceReferences()==2 && cp.regs[0x0807]==11+8+31);
        fencemem[1]=1;
        CHECK(p.submit.wait(1,&ringclock,100)==kIOReturnSuccess && p.object.deviceReferences()==1);
        CHECK(p.submit.detach()==kIOReturnSuccess);
    }
    /* A commit that poisons the ring retains every reference and disables execbuf. */
    {
        Path p;CHECK(exposed(p)==kIOReturnSuccess);
        cp.fail_publish=cp.publish+1;
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};
        uint32_t fence=0;
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnIOError);
        CHECK(!fence && p.submit.poisoned() && p.ring.poisoned());
        CHECK(p.submit.outstanding()==1 && p.submit.stats().poisoned_jobs==1);
        CHECK(p.object.deviceReferences()==2); /* never retired */
        CHECK(p.submit.detach()==kIOReturnBusy && p.submit.wait(1,&ringclock,10)==kIOReturnNotReady);
        CHECK(p.ring.detach()==kIOReturnBusy && p.vm.detach()==kIOReturnBusy);
        CHECK(p.object.release()==kIOReturnBusy);
    }
    /* A refused attach leaves both peers untouched. */
    {
        Path p;NativeAdrenoRing ring;NativeAdrenoSubmit submit;
        CHECK(submit.attach(nullptr,&ring)==kIOReturnBadArgument);
        CHECK(submit.attach(&p.vm,nullptr)==kIOReturnBadArgument);
        CHECK(submit.detach()==kIOReturnNotReady);
        CHECK(submit.submit(nullptr,1,0,nullptr)==kIOReturnBadArgument);
    }
    /* msm hangcheck: no fence progress with work pending is a hang once the CP state stops moving or after three progress retries; recovery
     * marks the guilty job's VM, moves the fence past it, restarts the ring and replays the later jobs with their own fences. */
    {
        Path p;CHECK(exposed(p)==kIOReturnSuccess);
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};
        uint32_t fence=0;
        for(uint32_t n=1;n<=3;++n)CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==n);
        bool hung=true;
        for(uint32_t tick=1;tick<=3;++tick) {
            cp.regs[0x0928]=0x1000*tick;   /* CP_IB1_BASE moves: progress */
            CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess && !hung);
        }
        cp.regs[0x0928]=0x9000;
        CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess && hung);   /* three retries spent */
        CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess && !hung);   /* progress retries start again: one retry for the changed state */
        static uint32_t restarted;restarted=~0u;
        auto restart=[](void *,NativeAdrenoRing *ring,uint32_t completed)->IOReturn {restarted=completed;return ring->restart(completed);};
        NativeAdrenoRecovery result{};
        const uint32_t refs=p.object.deviceReferences();
        CHECK(p.submit.recover(restart,nullptr,&ringclock,&result)==kIOReturnSuccess);
        CHECK(restarted==0 && result.fence==1 && result.replayed==3 && result.guilty==&p.vm && p.vm.hangs()==1 && !p.vm.unusable());
        CHECK(p.submit.recover(restart,nullptr,&ringclock,&result)==kIOReturnSuccess);
        CHECK(restarted==1 && result.fence==1 && result.replayed==2 && p.vm.hangs()==2);
        CHECK(fencemem[1]==1 && p.ring.lastSubmitted()==3 && p.submit.outstanding()==2 && p.object.deviceReferences()==refs-1);
        CHECK(p.submit.stats().restarts==2);
        fencemem[1]=3;
        CHECK(p.submit.wait(3,&ringclock,1000)==kIOReturnSuccess && p.submit.wait(2,&ringclock,1000)==kIOReturnSuccess);
        CHECK(p.submit.outstanding()==0);
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==4);
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==5);
        const uint32_t fault[]={2,0x800004,0,0};
        CHECK(p.submit.recover(restart,nullptr,&ringclock,&result,fault)==kIOReturnSuccess);
        CHECK(restarted==4 && result.fence==4 && result.replayed==1 && p.submit.outstanding()==1);
        CHECK(native_adreno_hang_job[0]==4 && native_adreno_hang_job[3]==1 && native_adreno_hang_job[5]==0x800000 &&
              native_adreno_hang_job[6]==p.handle && native_adreno_hang_job[7]==0x800004 && native_adreno_hang_job[8]==p.handle);
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==6);
        CHECK(p.submit.recover(restart,nullptr,&ringclock,&result,nullptr,false)==kIOReturnSuccess);
        CHECK(restarted==5 && result.fence==5 && result.replayed==1 && p.submit.outstanding()==1);
        /* A restart that fails leaves the submit object poisoned. */
        CHECK(p.submit.recover([](void *,NativeAdrenoRing *,uint32_t)->IOReturn {return kIOReturnIOError;},nullptr,&ringclock,&result)==kIOReturnIOError);
        CHECK(p.submit.poisoned());
    }
    /* A process VM's failed cache maintenance quarantines its pages, not the ring. */
    {
        Path p;CHECK(exposed(p)==kIOReturnSuccess);
        NativeAdrenoVm process;
        process.keepStreamsOnFailure();
        NativeAdrenoTablePages tables;
        ArmSmmu4KLiveArena arena;
        ArmSmmu4KLiveState state{};
        ArmSmmu4KLiveVisibility visibility;
        CHECK(NativeAdrenoPrepareSmmuMemory(&tables,32,40,0x800000,65536,0,16,&arena,&state,&visibility)==kIOReturnSuccess);
        ArmSmmu4KContextConfig config=context;
        config.lower=&arena.config;config.lower_tables=&state.tables;config.asid=2;config.ttbr0_switched=1;
        state.detached=1;state.context_offset=CB;
        NativeAdrenoVmRegion lower={&tables,&arena,&state};
        CHECK(process.attach(&smmuio,&config,&streams,&lower,nullptr,32,1000)==kIOReturnSuccess);
        NativeAdrenoMemory bad;
        CHECK(bad.allocate(8192,40,false,8192)==kIOReturnSuccess);
        uint64_t handle=0;
        CHECK(process.map(&bad,0,0x802000,3,0,2,&handle)==kIOReturnSuccess);
        p.object.declareSharedContext();
        uint64_t shared=0;
        CHECK(process.map(&p.object,0,0x804000,3,0,2,&shared)==kIOReturnSuccess);
        NativeAdrenoSubmitBuffer broken{handle,0x802000,4096}, healthy{p.handle,0x800000,4096};
        uint32_t fence=0;
        CHECK(p.submit.submit(&process,&broken,1,1,&fence,&ringclock)==kIOReturnSuccess && fence==1);
        CHECK(p.submit.submit(&healthy,1,0,&fence)==kIOReturnSuccess && fence==2);
        fixture.cache_fail_call=fixture.cache_calls+1;
        CHECK(process.publishMapped()==kIOReturnIOError && process.poisoned() && bad.quarantined());
        fixture.cache_fail_call=0;
        CHECK(!p.object.quarantined() && p.object.deviceReferences()==3);
        NativeAdrenoRecovery result{};
        auto restart=[](void *,NativeAdrenoRing *ring,uint32_t completed)->IOReturn {return ring->restart(completed);};
        CHECK(p.submit.recover(restart,nullptr,&ringclock,&result)==kIOReturnSuccess && result.replayed==2);
        CHECK(std::find(ringmem,ringmem+cp.regs[0x0807],0x70108000u)!=ringmem+cp.regs[0x0807]);  // CP_NOP
        CHECK(std::find(ringmem,ringmem+cp.regs[0x0807],0x802000u)==ringmem+cp.regs[0x0807]);  // No failed VM IB
        const auto refs=bad.deviceReferences();
        CHECK(refs==2);
        fencemem[1]=2;
        CHECK(p.submit.waitAll(&ringclock,1000)==kIOReturnSuccess && !p.submit.poisoned());
        CHECK(bad.quarantined() && bad.deviceReferences()==refs && p.submit.outstanding()==0);
        CHECK(p.submit.submit(&healthy,1,0,&fence)==kIOReturnSuccess && fence==3);
        fixture.cache_fail_call=fixture.cache_calls+1;
        CHECK(p.vm.publishMapped()==kIOReturnIOError && p.vm.poisoned() && p.object.quarantined());
        fixture.cache_fail_call=0;
        CHECK(p.submit.recover(restart,nullptr,&ringclock,&result)==kIOReturnIOError && p.submit.poisoned());
    }
    /* Slow head-of-ring job telemetry: a stall is recorded when the next fence's first timed-out wait closes it; under 16 ms is not;
     * the record names the pacing row, IBs and both lower-bound times; wait results and the stall stages are unchanged; the ring wraps. */
    {
        Path p;CHECK(exposed(p)==kIOReturnSuccess);
        NativeAdrenoSubmitPacingRows(pacing_fixture);
        NativeAdrenoSubmitBuffer one{p.handle,0x800000,4096},two[2]={{p.handle,0x800000,1024},{p.handle,0x801000,512}};
        /* The stall tracker is file-static and every Path restarts at fence 1 (the kernel's fences only grow): a filler fence makes A's
         * first timed-out wait a real change of head whatever the blocks above left behind; the counts are taken after it. */
        uint32_t filler=0,a=0,b=0,c=0;
        clock_us=500;
        CHECK(p.submit.submit(&p.vm,&one,1,0,&filler,&ringclock,nullptr)==kIOReturnSuccess && filler==1);
        CHECK(p.submit.wait(filler,&ringclock,0)==kIOReturnTimeout);
        fencemem[1]=filler;CHECK(p.submit.wait(filler,&ringclock,0)==kIOReturnSuccess);
        clock_us=1000;
        CHECK(p.submit.submit(&p.vm,&one,1,0,&a,&ringclock,&pacing_fixture[2])==kIOReturnSuccess && a==2);
        clock_us=3000;CHECK(p.submit.wait(a,&ringclock,0)==kIOReturnTimeout);   /* first timed-out wait: A is the head */
        const uint32_t base=native_adreno_slow_job_count;
        uint32_t row2[4],none[4];
        std::memcpy(row2,(const void *)native_adreno_slow_client[2],sizeof row2);std::memcpy(none,(const void *)native_adreno_slow_client[8],sizeof none);
        clock_us=30000;CHECK(p.submit.wait(a,&ringclock,0)==kIOReturnTimeout);  /* 27 ms at the head, nudged at 5 ms */
        fencemem[1]=a;CHECK(p.submit.wait(a,&ringclock,0)==kIOReturnSuccess);
        CHECK(native_adreno_slow_job_count==base);   /* not closed until the next fence's timed-out wait */
        CHECK(p.submit.submit(&p.vm,two,2,0,&b,&ringclock,nullptr)==kIOReturnSuccess && b==3);
        clock_us=31000;CHECK(p.submit.wait(b,&ringclock,0)==kIOReturnTimeout);
        CHECK(native_adreno_slow_job_count==base+1);
        {
            const volatile NativeAdrenoSlowJob &r=native_adreno_slow_job[base%NativeAdrenoSlowJobs];
            CHECK(r.fence==a && r.client==2 && r.ibs==1 && r.ib_dwords==1024 && r.head_ms==27 && r.submit_ms==29 && r.stage==0x80);
        }
        CHECK(native_adreno_slow_client[2][0]==row2[0]+1 && native_adreno_slow_client[2][1]==row2[1] &&
              native_adreno_slow_client[2][2]==row2[2]+1 && native_adreno_slow_client[2][3]==row2[3]+27);
        /* B leaves after 4 ms: counted by native_adreno_fence_pending as before, not recorded here. */
        clock_us=35000;CHECK(p.submit.wait(b,&ringclock,0)==kIOReturnTimeout);
        fencemem[1]=b;CHECK(p.submit.wait(b,&ringclock,0)==kIOReturnSuccess);
        CHECK(p.submit.submit(&p.vm,&one,1,0,&c,&ringclock,&pacing_fixture[2])==kIOReturnSuccess && c==4);
        clock_us=36000;CHECK(p.submit.wait(c,&ringclock,0)==kIOReturnTimeout);
        CHECK(native_adreno_slow_job_count==base+1);
        /* C stays 70 ms: the 50 ms stage still runs (unchanged), and the record says so. No pacing row on the next job: row 8. */
        const uint32_t kicks=native_adreno_unstick[0];
        clock_us=106000;CHECK(p.submit.wait(c,&ringclock,0)==kIOReturnTimeout);
        CHECK(native_adreno_unstick[0]==kicks+1);
        fencemem[1]=c;CHECK(p.submit.wait(c,&ringclock,0)==kIOReturnSuccess);
        uint32_t f=0;
        CHECK(p.submit.submit(&p.vm,two,2,0,&f,&ringclock,nullptr)==kIOReturnSuccess && f==5);
        clock_us=107000;CHECK(p.submit.wait(f,&ringclock,0)==kIOReturnTimeout);
        CHECK(native_adreno_slow_job_count==base+2);
        {
            const volatile NativeAdrenoSlowJob &r=native_adreno_slow_job[(base+1)%NativeAdrenoSlowJobs];
            CHECK(r.fence==c && r.client==2 && r.head_ms==70 && r.submit_ms==71 && r.stage==(1|0x80));
        }
        CHECK(native_adreno_slow_client[2][1]==row2[1]+1 && native_adreno_slow_client[2][2]==row2[2]+2);
        /* Twenty more 20 ms jobs without a pacing row: the newest sixteen are kept, the count keeps going, row 8 counts all. */
        for(unsigned k=0;k<20;++k) {
            const uint32_t head=f;
            clock_us+=20000;CHECK(p.submit.wait(head,&ringclock,0)==kIOReturnTimeout);
            fencemem[1]=head;CHECK(p.submit.wait(head,&ringclock,0)==kIOReturnSuccess);
            CHECK(p.submit.submit(&p.vm,two,2,0,&f,&ringclock,nullptr)==kIOReturnSuccess && f==head+1);
            clock_us+=1000;CHECK(p.submit.wait(f,&ringclock,0)==kIOReturnTimeout);
        }
        CHECK(native_adreno_slow_job_count==base+22);
        CHECK(native_adreno_slow_client[8][0]==none[0]+20 && native_adreno_slow_client[8][2]==none[2]);
        {
            const volatile NativeAdrenoSlowJob &r=native_adreno_slow_job[(base+21)%NativeAdrenoSlowJobs];
            CHECK(r.fence==f-1 && r.client==0xff && r.ibs==2 && r.ib_dwords==384 && r.head_ms==20);
        }
        /* A submission without a clock records no submit time. */
        fencemem[1]=f;CHECK(p.submit.wait(f,&ringclock,0)==kIOReturnSuccess);
        uint32_t g=0,h=0;
        CHECK(p.submit.submit(&p.vm,&one,1,0,&g,nullptr,&pacing_fixture[1])==kIOReturnSuccess);
        clock_us+=1000;CHECK(p.submit.wait(g,&ringclock,0)==kIOReturnTimeout);
        clock_us+=17000;CHECK(p.submit.wait(g,&ringclock,0)==kIOReturnTimeout);
        fencemem[1]=g;CHECK(p.submit.wait(g,&ringclock,0)==kIOReturnSuccess);
        CHECK(p.submit.submit(&p.vm,&one,1,0,&h,&ringclock,nullptr)==kIOReturnSuccess);
        clock_us+=1000;CHECK(p.submit.wait(h,&ringclock,0)==kIOReturnTimeout);
        {
            const volatile NativeAdrenoSlowJob &r=native_adreno_slow_job[(base+22)%NativeAdrenoSlowJobs];
            CHECK(native_adreno_slow_job_count==base+23 && r.fence==g && r.client==1 && r.head_ms==17 && r.submit_ms==0);
        }
        fencemem[1]=h;CHECK(p.submit.wait(h,&ringclock,0)==kIOReturnSuccess);
        CHECK(p.submit.outstanding()==0 && !p.submit.poisoned() && p.submit.detach()==kIOReturnSuccess);
    }
    /* Mode 1: a submission from another process VM while earlier work runs (a GPU hang) answers busy after a short wait, writes
     * nothing and keeps no reference; once the work is done the same submission switches the table and runs. */
    {
        Path p;CHECK(exposed(p)==kIOReturnSuccess);
        NativeAdrenoVm process;
        process.keepStreamsOnFailure();
        NativeAdrenoTablePages tables;
        ArmSmmu4KLiveArena arena;
        ArmSmmu4KLiveState state{};
        ArmSmmu4KLiveVisibility visibility;
        CHECK(NativeAdrenoPrepareSmmuMemory(&tables,32,40,0x800000,65536,0,16,&arena,&state,&visibility)==kIOReturnSuccess);
        ArmSmmu4KContextConfig config=context;
        config.lower=&arena.config;config.lower_tables=&state.tables;config.asid=2;config.ttbr0_switched=1;
        state.detached=1;state.context_offset=CB;
        NativeAdrenoVmRegion lower={&tables,&arena,&state};
        CHECK(process.attach(&smmuio,&config,&streams,&lower,nullptr,32,1000)==kIOReturnSuccess);
        NativeAdrenoMemory other;
        CHECK(other.allocate(8192,40,false,8192)==kIOReturnSuccess);
        uint64_t handle=0;
        CHECK(process.map(&other,0,0x802000,3,0,2,&handle)==kIOReturnSuccess);
        static struct {unsigned writes;uint64_t ttbr0;} tw;tw={};
        auto write=[](void *,uint64_t ttbr0)->IOReturn {++tw.writes;tw.ttbr0=ttbr0;return kIOReturnSuccess;};
        CHECK(p.submit.setTableSwitching(1,write,nullptr)==kIOReturnSuccess);
        NativeAdrenoSubmitBuffer mine{p.handle,0x800000,4096},theirs{handle,0x802000,4096};
        uint32_t a=0,b=0;
        CHECK(p.submit.submit(&mine,1,0,&a)==kIOReturnSuccess && a==1);   /* the default VM's job, still running */
        const uint32_t wptr=cp.regs[0x0807];const auto refs=other.deviceReferences();
        const uint64_t began=clock_us;
        CHECK(p.submit.submit(&process,&theirs,1,1,&b,&ringclock)==kIOReturnBusy && b==0);
        CHECK(clock_us-began>=NativeAdrenoSubmitSwitchWaitUs && clock_us-began<NativeAdrenoSubmitSwitchWaitUs+5000);   /* not 2 s */
        CHECK(cp.regs[0x0807]==wptr && tw.writes==0 && other.deviceReferences()==refs && p.submit.outstanding()==1 && !p.submit.poisoned());
        /* Busy again while it still runs; then it finishes and the retry switches and submits. */
        CHECK(p.submit.submit(&process,&theirs,1,1,&b,&ringclock)==kIOReturnBusy);
        fencemem[1]=a;
        CHECK(p.submit.submit(&process,&theirs,1,1,&b,&ringclock)==kIOReturnSuccess && b==2);
        CHECK(tw.writes==1 && tw.ttbr0==process.ttbr0() && cp.regs[0x0807]!=wptr && other.deviceReferences()==refs+1);
        fencemem[1]=b;
        CHECK(p.submit.waitAll(&ringclock,1000)==kIOReturnSuccess && p.submit.outstanding()==0 && other.deviceReferences()==refs);
        CHECK(p.submit.forgetVm(&process,&ringclock,1000)==kIOReturnSuccess && tw.writes==2 && tw.ttbr0==p.vm.ttbr0());
    }
    std::printf("PASS: submit, hang replay, failed restart, and poisoned process VM isolation\n");
    std::printf("PASS: slow head-of-ring job telemetry\n");
    std::printf("PASS: mode-1 table switch answers busy instead of failing a submission\n");
}
/* Physical-page maintenance (imported BOs): record it; no host page is touched. */
/* Host double: the page attribute change of user BOs has no host equivalent (no host page is touched). */
IOReturn NativeAdrenoSetPagesCacheMode(const NativeAdrenoPhysicalSpan *spans,size_t count,bool){return spans && count?kIOReturnSuccess:kIOReturnBadArgument;}
bool NativeAdrenoPagesUncached(const NativeAdrenoPhysicalSpan *,size_t){return false;}
IOReturn NativeAdrenoReassertWriteCombined(const NativeAdrenoPhysicalSpan *spans,size_t count,uint32_t *reset)
{return spans && count && reset?kIOReturnSuccess:kIOReturnBadArgument;}
IOReturn NativeAdrenoMaintainPhysicalPages(uint64_t physical,size_t bytes,NativeAdrenoCacheOperation op)
{
    if(!physical || !bytes || ((physical|bytes)&4095) || op>NativeAdrenoInvalidate)std::abort();
    ++fixture.physical_calls;fixture.physical_bytes+=bytes;return kIOReturnSuccess;
}
