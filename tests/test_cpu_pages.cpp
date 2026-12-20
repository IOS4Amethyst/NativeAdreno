/* SPDX-License-Identifier: MIT */
/* 4 KiB and 16 KiB CPU pages over host doubles (https://unixnu.com/porting/page-tables): the EL1 geometry decoder, the CPU-page walk the
 * attribute calls use, and BOs, pool cuts and SMMU table pages that take whole CPU pages while their spans and sizes stay 4 KiB. */
#include "XnuMemoryFixture.h"
#include "NativeAdrenoMemory.h"
#include "NativeAdrenoSmmuMemory.h"
#include <cstdio>
#include <vector>
#define CHECK(x) do {if(!(x)){std::fprintf(stderr,"line %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
static std::vector<size_t> owned_bytes;
static std::vector<std::pair<uint64_t,size_t>> physical_ranges;
static std::vector<uint64_t> attribute_pages;
IOReturn NativeAdrenoQueryCpuPages(NativeAdrenoCpuState *out) {CHECK(out);*out={};return fixture.cpu_status;}
IOReturn NativeAdrenoMaintainOwnedPages(void *mapping,size_t bytes,NativeAdrenoCacheOperation)
{
    CHECK(mapping && bytes && !(((uintptr_t)mapping|bytes)&4095));
    owned_bytes.push_back(bytes);++fixture.cache_calls;return kIOReturnSuccess;
}
IOReturn NativeAdrenoMaintainPhysicalPages(uint64_t physical,size_t bytes,NativeAdrenoCacheOperation)
{
    CHECK(physical && bytes && !((physical|bytes)&4095));
    physical_ranges.push_back({physical,bytes});return kIOReturnSuccess;
}
/* As the kernel's: validate, then one attribute call for each CPU page. */
IOReturn NativeAdrenoSetPagesCacheMode(const NativeAdrenoPhysicalSpan *spans,size_t count,bool)
{
    uint64_t pages=0;
    if(!NativeAdrenoCpuPagesValid(spans,count,NativeAdrenoCpuPageBytes(),gPhysBase,gPhysSize,&pages))return kIOReturnBadArgument;
    NativeAdrenoEachCpuPage(spans,count,NativeAdrenoCpuPageBytes(),[](uint64_t page) {attribute_pages.push_back(page);});
    CHECK(attribute_pages.size()>=pages);
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoReassertWriteCombined(const NativeAdrenoPhysicalSpan *,size_t,uint32_t *) {return kIOReturnSuccess;}
bool NativeAdrenoPagesUncached(const NativeAdrenoPhysicalSpan *,size_t) {return false;}
void NativeAdrenoNotePhase(unsigned,size_t) {}
extern "C" unsigned int native_pmap_user_mappings(ppnum_t,void **,uint64_t *,char *) {return 0;}
static void reset(size_t page)
{
    CHECK(fixture.live.empty() && fixture.metadata.empty());
    fixture=MemoryFixture{};fixture.cpu_page_bytes=page;
    owned_bytes.clear();physical_ranges.clear();attribute_pages.clear();
}
static size_t spanBytes(const NativeAdrenoMemory &m)
{size_t n=0;for(size_t i=0;i<m.spanCount();++i)n+=m.spans()[i].bytes;return n;}
int main()
{
    unsigned checks=0;
    /* The decoder: TG0/TG1, the kernel and kernel_map page sizes, the MMU and an aligned TTBR1, for each page size it was compiled for. */
    {
        const NativeAdrenoCpuState k4{UINT64_C(2)<<30,0,0x40000000,1,4096,4096};
        const NativeAdrenoCpuState k16{(UINT64_C(1)<<30)|(UINT64_C(2)<<14),0,0x40000000,1,16384,16384};
        CHECK(NativeAdrenoCpuGeometryMatches(k4,4096) && !NativeAdrenoCpuGeometryMatches(k4,16384));
        CHECK(NativeAdrenoCpuGeometryMatches(k16,16384) && !NativeAdrenoCpuGeometryMatches(k16,4096));
        NativeAdrenoCpuState bad=k16;bad.kernel_map_page_bytes=4096;CHECK(!NativeAdrenoCpuGeometryMatches(bad,16384));
        bad=k16;bad.sctlr=0;CHECK(!NativeAdrenoCpuGeometryMatches(bad,16384));
        bad=k16;bad.ttbr1=0x40001000;CHECK(!NativeAdrenoCpuGeometryMatches(bad,16384));   /* a 4 KiB-aligned root under a 16 KiB granule */
        bad=k16;bad.tcr=UINT64_C(1)<<30;CHECK(!NativeAdrenoCpuGeometryMatches(bad,16384));   /* TG0 still 4 KiB */
        CHECK(!NativeAdrenoCpuGeometryMatches(k16,8192) && !NativeAdrenoCpuGeometryMatches(k4,65536));
        checks+=11;
    }
    /* The CPU-page walk: 4 KiB spans touching the same 16 KiB page are one page; validation refuses before any visit. */
    {
        const NativeAdrenoPhysicalSpan spans[]={{0,0x80001000,0x2000},{0x2000,0x80003000,0x1000},{0x3000,0x80008000,0x5000}};
        uint64_t pages=0;
        CHECK(NativeAdrenoCpuPagesValid(spans,3,16384,0x80000000,0x10000000,&pages) && pages==3);   /* 0x80000000, 0x80008000, 0x8000c000 */
        std::vector<uint64_t> seen;
        NativeAdrenoEachCpuPage(spans,3,16384,[&](uint64_t page) {seen.push_back(page);});
        CHECK((seen==std::vector<uint64_t>{0x80000000,0x80008000,0x8000c000}));
        CHECK(NativeAdrenoCpuPagesValid(spans,3,4096,0x80000000,0x10000000,&pages) && pages==8);
        const NativeAdrenoPhysicalSpan odd[]={{0,0x80000800,0x1000}};
        CHECK(!NativeAdrenoCpuPagesValid(odd,1,16384,0x80000000,0x10000000,&pages));
        const NativeAdrenoPhysicalSpan edge[]={{0,0x8fffd000,0x1000}};   /* its CPU page ends at the DRAM end: inside */
        CHECK(NativeAdrenoCpuPagesValid(edge,1,16384,0x80000000,0x10000000,&pages) && pages==1);
        const NativeAdrenoPhysicalSpan below[]={{0,0x80001000,0x1000}};   /* its CPU page starts below the DRAM base */
        CHECK(!NativeAdrenoCpuPagesValid(below,1,16384,0x80004000,0x10000000,&pages));
        CHECK(!NativeAdrenoCpuPagesValid(spans,3,8192,0x80000000,0x10000000,&pages) && !NativeAdrenoCpuPagesValid(nullptr,1,16384,0,1,&pages));
        checks+=8;
    }
    /* A 4 KiB kernel: nothing changes. */
    reset(4096);
    {
        NativeAdrenoMemory m;
        CHECK(!m.allocate(4096,40,false,4096) && m.bytes()==4096 && m.backingBytes()==4096 && fixture.live.size()==1 && fixture.live[0]->bytes==4096);
        CHECK(owned_bytes==std::vector<size_t>{4096});
        CHECK(!m.makeWriteCombined() && attribute_pages.size()==1);
        CHECK(!m.release());
        NativeAdrenoMemory s;
        CHECK(!s.allocateSystem(8192,40,8192,true) && s.backingBytes()==8192 && fixture.live[0]->bytes==8192 && physical_ranges.size()==s.spanCount());
        CHECK(!s.release());
        checks+=6;
    }
    /* A 16 KiB kernel: a 4 KiB BO takes a whole CPU page, zeroed and cleaned; its span, size and GPU mapping stay 4 KiB. */
    reset(16384);
    {
        NativeAdrenoMemory m;
        CHECK(NativeAdrenoCpuBacking(4096)==16384 && NativeAdrenoCpuBacking(20480)==32768 && NativeAdrenoCpuBacking(SIZE_MAX-100)==0);
        CHECK(!m.allocate(4096,40,false,4096) && m.bytes()==4096 && m.backingBytes()==16384);
        CHECK(fixture.live.size()==1 && fixture.live[0]->bytes==16384 && m.spanCount()==1 && spanBytes(m)==4096);
        const unsigned char *bytes=static_cast<const unsigned char *>(m.mapping());
        bool zero=true;for(size_t i=0;i<16384;++i)zero=zero && !bytes[i];   /* the double fills 0xa5: the tail is zeroed too */
        CHECK(zero && owned_bytes==std::vector<size_t>{16384});
        /* The attribute is the whole CPU page's, cleaned whole first. */
        CHECK(!m.makeWriteCombined() && attribute_pages.size()==1 && attribute_pages[0]==m.spans()[0].physical && owned_bytes.back()==16384);
        /* An import of the tail of that page would alias the BO: the owned-page map covers the whole CPU page. */
        const NativeAdrenoPhysicalSpan tail{0,m.spans()[0].physical+12288,4096};
        CHECK(NativeAdrenoMemory::ownsAnyPage(&tail,1));
        CHECK(!m.release());
        CHECK(!NativeAdrenoMemory::ownsAnyPage(&tail,1));
        NativeAdrenoMemory n;
        CHECK(!n.allocate(20480,40,true,20480) && n.backingBytes()==32768 && fixture.live[0]->bytes==32768 && spanBytes(n)==20480);
        CHECK(!n.release());
        checks+=10;
    }
    /* System memory: a CPU-page multiple from the VM, the tail's lines handled with the BO's. */
    reset(16384);
    {
        NativeAdrenoMemory s;
        CHECK(!s.allocateSystem(4096,40,4096,true) && s.backingBytes()==16384 && fixture.live[0]->bytes==16384 && spanBytes(s)==4096);
        CHECK(physical_ranges.size()==2 && physical_ranges[0].second==4096 && physical_ranges[1]==std::make_pair(s.spans()[0].physical+4096,size_t(12288)));
        CHECK(!s.release());
        checks+=3;
    }
    /* SMMU table pages: each is one whole CPU page, its table the first 4 KiB; a BO page inside one is refused as an overlap. */
    for(size_t page:{size_t(4096),size_t(16384)}) {
        reset(page);
        NativeAdrenoTablePages tables;
        CHECK(!tables.begin(40));
        uint64_t physical=0;volatile uint64_t *mapping=nullptr;
        const ArmSmmu4KTablePages *p=tables.provider();
        CHECK(p && !p->allocate(p->cookie,&physical,&mapping) && physical && mapping);
        CHECK(fixture.live.size()==1 && fixture.live[0]->bytes==page && !(physical&(page-1)));
        CHECK(p->overlaps(p->cookie,physical+page-4096,4096) && !p->overlaps(p->cookie,physical+page,4096));
        CHECK(!tables.release());
        checks+=4;
    }
    /* Last, as the pool lives on: it is cut in whole CPU pages: two 4 KiB BOs land 16 KiB apart and give 16 KiB back each. */
    reset(16384);
    {
        CHECK(NativeAdrenoMemory::reservePool(40,(1u<<20)+4096)==kIOReturnBadArgument);
        CHECK(!NativeAdrenoMemory::reservePool(40,1u<<20));
        NativeAdrenoMemory a,b;
        CHECK(!a.allocatePooled(4096,40,4096,false) && !b.allocatePooled(4096,40,4096,false));
        CHECK(a.backingBytes()==16384 && spanBytes(a)==4096 && spanBytes(b)==4096);
        const uint64_t pa=a.spans()[0].physical,pb=b.spans()[0].physical;
        CHECK(!(pa&16383) && !(pb&16383) && (pa>pb?pa-pb:pb-pa)==16384);
        CHECK(!a.release() && !b.release());
        NativeAdrenoMemory c;   /* the freed pages merged back: the first cut is at the chunk's start again */
        CHECK(!c.allocatePooled(4096,40,4096,false) && c.spans()[0].physical==(pa<pb?pa:pb));
        CHECK(!c.release());
        checks+=7;
    }
    std::printf("PASS: %u checks: 16 KiB and 4 KiB geometry decode, CPU-page walk, whole-page BOs, system tails, pool cuts and table pages\n",checks);
    return 0;
}
