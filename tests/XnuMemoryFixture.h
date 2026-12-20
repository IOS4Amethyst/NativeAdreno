/* SPDX-License-Identifier: MIT */
/* Deliberately small authored host doubles, not original XNU headers or ABI. */
#ifndef NATIVE_ADRENO_XNU_MEMORY_FIXTURE_H
#define NATIVE_ADRENO_XNU_MEMORY_FIXTURE_H
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <vector>
using IOReturn=int;
using IOOptionBits=unsigned;
using IOByteCount=size_t;
using addr64_t=uint64_t;
constexpr IOReturn kIOReturnSuccess=0,kIOReturnBadArgument=1,kIOReturnBusy=2,
 kIOReturnNoResources=3,kIOReturnNoMemory=4,kIOReturnUnsupported=5,
 kIOReturnNotReady=6,kIOReturnIOError=7,kIOReturnTimeout=8,kIOReturnNotFound=9,kIOReturnInternalError=10,kIOReturnNotPermitted=11,kIOReturnNoSpace=12;
constexpr unsigned kIOMapAnywhere=1,kIOMapWriteCombineCache=0x400;
using IODirection=unsigned;
constexpr unsigned kIODirectionOut=2,kIODirectionInOut=3,kIOMemoryMapperNone=0x800,kIOMemoryPhysicallyContiguous=0x10,kIOMemoryPersistent=0x10000,
 kIOMemoryPageable=0x20;
/* The kernel's physical range (phystokv's), wide enough for every fixture address. */
extern "C" {inline uint64_t gPhysBase=0,gPhysSize=UINT64_C(1)<<36;}
inline void *IOMallocZero(size_t bytes) {return std::calloc(1,bytes);}
inline void *kernel_task=reinterpret_cast<void *>(1);
using task_t=void *;
/* ScatterUnlessContiguous: what the tablet does, one physical page per span unless the caller asked for contiguous memory. */
enum SegmentMode {Contiguous,Scattered,ZeroPhysical,UnalignedPhysical,ShortSegment,HighPhysical,Paired,ScatterUnlessContiguous};
class IOBufferMemoryDescriptor;
struct MemoryFixture {
    unsigned created=0,prepared=0,completed=0,released=0,cache_calls=0,segment_calls=0;
    unsigned pageable=0,write_combined_entries=0;   /* inTaskWithOptions: pageable buffers with no task, those with a write-combined entry */
    unsigned allocation_fail_count=0;
    bool allocation_fail=false,prepare_fail=false,complete_fail=false,metadata_fail=false;
    bool write_protected_imports=false;   /* user ranges that can only be pinned for reading: prepare() of a writable one reports KERN_PROTECTION_FAILURE */
    bool null_mapping=false,unaligned_mapping=false,wrong_length=false;
    unsigned cache_fail_call=0;
    uint64_t next_physical=0x30000000;
    size_t contiguous_limit=0;   /* nonzero: physically contiguous requests above this many bytes fail (a fragmented tablet) */
    unsigned imported=0,imports_live=0;
    unsigned devices_live=0,device_ranges=0,maps_live=0,last_map_options=0;bool map_fail=false;   /* IODeviceMemory doubles */
    unsigned physical_calls=0;size_t physical_bytes=0;   /* NativeAdrenoMaintainPhysicalPages doubles */
    IOReturn cpu_status=kIOReturnSuccess;
    size_t cpu_page_bytes=4096;   /* NativeAdrenoCpuPageBytes: 16384 stands for a 16 KiB kernel */
    SegmentMode mode=Contiguous;
    std::vector<IOBufferMemoryDescriptor *> live;
    std::vector<void *> metadata;
    std::vector<unsigned> cache_operations;
};
inline MemoryFixture fixture;
/* The kernel's PAGE_SIZE (NativeAdrenoCpu.cpp is not built on the host). Weak, as every test links several users of this header. */
__attribute__((weak)) size_t NativeAdrenoCpuPageBytes() {return fixture.cpu_page_bytes;}
inline void *fixtureMetadata(size_t bytes) {
    if(fixture.metadata_fail)return nullptr;
    void *p=std::calloc(1,bytes);if(p)fixture.metadata.push_back(p);return p;
}
inline void fixtureMetadataFree(void *p) {
    auto at=std::find(fixture.metadata.begin(),fixture.metadata.end(),p);
    if(at==fixture.metadata.end())std::abort();fixture.metadata.erase(at);std::free(p);
}
#define IONewData(type,count) static_cast<type *>(fixtureMetadata(sizeof(type)*(count)))
#define IODeleteData(ptr,type,count) do {fixtureMetadataFree(ptr);ptr=nullptr;}while(0)
class IOBufferMemoryDescriptor {
public:
    void *raw=nullptr;
    size_t bytes=0;
    uint64_t mask=0;
    uint64_t physical_base=0;
    bool contiguous=false,unmapped=false;
    unsigned retains=1;
    /* Pageable memory with no task, as allocateSystem asks: no kernel mapping (getBytesNoCopy is null); raw stands for its pages. */
    static IOBufferMemoryDescriptor *inTaskWithOptions(void *task,unsigned options,size_t bytes,size_t alignment) {
        if(task || !(options&kIOMemoryMapperNone) || !(options&kIOMemoryPageable) || alignment!=fixture.cpu_page_bytes ||
            bytes%fixture.cpu_page_bytes)std::abort();
        if(fixture.allocation_fail)return nullptr;
        if(fixture.allocation_fail_count) {--fixture.allocation_fail_count;return nullptr;}
        auto *d=new IOBufferMemoryDescriptor;
        d->bytes=bytes;d->mask=~UINT64_C(0);d->physical_base=fixture.next_physical;d->unmapped=true;
        fixture.next_physical+=2*bytes+0x10000;
        if(posix_memalign(&d->raw,fixture.cpu_page_bytes,bytes+4096))std::abort();
        std::memset(d->raw,0,bytes+4096);
        ++fixture.created;++fixture.pageable;if(options&kIOMapWriteCombineCache)++fixture.write_combined_entries;
        fixture.live.push_back(d);return d;
    }
    void retain() {++retains;}
    static IOBufferMemoryDescriptor *inTaskWithPhysicalMask(void *task,unsigned options,size_t bytes,uint64_t mask) {
        if(task!=kernel_task || !(options&kIOMemoryMapperNone))std::abort();
        if(fixture.allocation_fail)return nullptr;
        if(fixture.allocation_fail_count) {--fixture.allocation_fail_count;return nullptr;}
        if(fixture.contiguous_limit && (options&kIOMemoryPhysicallyContiguous) && bytes>fixture.contiguous_limit)return nullptr;
        auto *d=new IOBufferMemoryDescriptor;
        d->bytes=bytes;d->mask=mask;d->physical_base=fixture.next_physical;d->contiguous=options&kIOMemoryPhysicallyContiguous;
        fixture.next_physical+=2*bytes+0x10000;
        if(posix_memalign(&d->raw,fixture.cpu_page_bytes,bytes+4096))std::abort();
        std::memset(d->raw,0xa5,bytes+4096);++fixture.created;fixture.live.push_back(d);return d;
    }
    IOReturn prepare() {++fixture.prepared;return fixture.prepare_fail?kIOReturnIOError:kIOReturnSuccess;}
    IOReturn complete() {++fixture.completed;return fixture.complete_fail?kIOReturnIOError:kIOReturnSuccess;}
    void release() {
        if(--retains)return;
        ++fixture.released;auto at=std::find(fixture.live.begin(),fixture.live.end(),this);
        if(at==fixture.live.end())std::abort();fixture.live.erase(at);std::free(raw);delete this;
    }
    void *getBytesNoCopy() {return unmapped || fixture.null_mapping?nullptr:static_cast<char *>(raw)+(fixture.unaligned_mapping?8:0);}
    size_t getLength() {return bytes+(fixture.wrong_length?4096:0);}
    uint64_t getPhysicalSegment(size_t offset,size_t *length,unsigned options) {
        if((offset&4095) || offset>=bytes || options!=kIOMemoryMapperNone)std::abort();
        ++fixture.segment_calls;*length=bytes-offset;
        uint64_t base=physical_base,physical=base+offset;
        if(fixture.mode==Scattered || (fixture.mode==ScatterUnlessContiguous && !contiguous)) {
            physical=base+2*offset;
            if(fixture.mode==ScatterUnlessContiguous)*length=4096;
        }
        if(fixture.mode==Paired)physical=base+offset+((offset/8192)*4096);
        if(offset==4096) {
            if(fixture.mode==ZeroPhysical)physical=0;
            if(fixture.mode==UnalignedPhysical)++physical;
            if(fixture.mode==ShortSegment)*length=4095;
            if(fixture.mode==HighPhysical)physical=(mask|4095)+1;
        }
        return physical;
    }
};
class IOMemoryMap;
/* A user range pinned with withAddressRange/prepare: pages at a fixed physical stride (every other page), so imports are scattered. */
class IOMemoryDescriptor {
public:
    uint64_t address=0,bytes=0,physical_base=0;unsigned options=0;
    void *device_raw=nullptr;   /* IODeviceMemory: host pages standing in for the physical range */
    static IOMemoryDescriptor *withAddressRange(uint64_t address,uint64_t bytes,unsigned options,task_t task) {
        if(!task || task==kernel_task || !(options&kIOMemoryMapperNone))std::abort();
        if(fixture.allocation_fail)return nullptr;
        auto *d=new IOMemoryDescriptor;d->options=options;d->address=address;d->bytes=bytes;d->physical_base=fixture.next_physical;
        fixture.next_physical+=2*bytes+0x10000;++fixture.imported;++fixture.imports_live;return d;
    }
    IOReturn prepare() {++fixture.prepared;if(fixture.write_protected_imports && (options&1))return 2;return fixture.prepare_fail?kIOReturnIOError:kIOReturnSuccess;}
    IOReturn complete() {++fixture.completed;return fixture.complete_fail?kIOReturnIOError:kIOReturnSuccess;}
    void release() {if(device_raw) {--fixture.devices_live;std::free(device_raw);} else --fixture.imports_live;delete this;}
    IOMemoryMap *map(unsigned options);
    uint64_t getLength() {return bytes;}
    uint64_t getPhysicalSegment(size_t offset,size_t *length,unsigned options) {
        if((offset&4095) || offset>=bytes || options!=kIOMemoryMapperNone)std::abort();
        ++fixture.segment_calls;*length=4096;return physical_base+2*offset;
    }
};
/* A mapping of an IODeviceMemory range: the host pages behind it, filled 0xa5 so a missed zero shows. */
class IOMemoryMap {
public:
    void *va=nullptr;unsigned options=0;
    uint64_t getVirtualAddress() {return reinterpret_cast<uintptr_t>(va);}
    void release() {--fixture.maps_live;delete this;}
};
inline IOMemoryMap *IOMemoryDescriptor::map(unsigned map_options) {
    if(!device_raw)std::abort();
    if(fixture.map_fail)return nullptr;
    auto *m=new IOMemoryMap;m->va=device_raw;m->options=map_options;++fixture.maps_live;fixture.last_map_options=map_options;return m;
}
/* withRange over an existing physical range (the board's reserved pool); no page is allocated from the VM. */
class IODeviceMemory : public IOMemoryDescriptor {
public:
    static IOMemoryDescriptor *withRange(uint64_t physical,uint64_t bytes) {
        if(fixture.allocation_fail)return nullptr;
        auto *d=new IODeviceMemory;d->physical_base=physical;d->bytes=bytes;
        if(posix_memalign(&d->device_raw,4096,bytes))std::abort();
        std::memset(d->device_raw,0xa5,bytes);++fixture.devices_live;++fixture.device_ranges;return d;
    }
};
/* Clock and pmap types the driver's bookkeeping names; the host never measures with them. */
using ppnum_t=uint32_t;
inline uint64_t mach_absolute_time() {static uint64_t now;return ++now;}
inline void nanoseconds_to_absolutetime(uint64_t ns,uint64_t *out) {*out=ns;}
inline void IODelay(unsigned) {}
#endif
