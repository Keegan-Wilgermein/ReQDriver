/*
    ReQDriver.c

    Re-Q's audio driver: an AudioServerPlugIn that gives the Mac one output
    device, "Re-Q", whose audio Re-Q reads back from a hidden companion
    device, "Re-Q Loopback", processes, and plays to the real outputs.

    Derived from BlackHole (https://github.com/ExistentialAudio/BlackHole),
    Copyright (C) 2019 Existential Audio Inc., licensed under the GNU General
    Public License v3.0. This modified version is also licensed under the GNU
    GPL v3.0 - see LICENSE. It is not BlackHole and uses none of its name or
    branding.

    What it adds over a plain loopback, all of it listenable:
    - a channel count Re-Q (or Audio MIDI Setup) sets, 1 to 256, as the
      stream format;
    - a presentation latency Re-Q sets ('ReQl'), so players delay video to
      match what's really playing;
    - volume and mute controls that never change the audio: a key press is
      reported as an event ('ReQk') instead, for Re-Q to act on;
    - a sample-rate lock ('ReQr');
    - whether anything is playing ('ReQa'), and which apps are ('ReQA');
    - apps routed onto their own lanes ('ReQm'): taken out of the mix and
      carried on extra channels of the loopback, after the main ones, so
      Re-Q can place each app on its own speakers. Channels past an app's
      lanes stay in the mix;
    - its version ('ReQv').
*/

#include <CoreAudio/AudioServerPlugIn.h>
#include <Accelerate/Accelerate.h>
#include <dispatch/dispatch.h>
#include <mach/mach_time.h>
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include <string.h>
#include <sys/syslog.h>

//==================================================================================================
#pragma mark Macros

#if DEBUG
#define DebugMsg(inFormat, ...) syslog(LOG_NOTICE, "ReQDriver: " inFormat, ##__VA_ARGS__)
#else
#define DebugMsg(inFormat, ...)
#endif

#ifndef REQ_VERSION
#define REQ_VERSION "0.1.0"
#endif

//==================================================================================================
#pragma mark Objects and constants

enum
{
    kObjectID_PlugIn = kAudioObjectPlugInObject,
    kObjectID_Box = 2,
    kObjectID_Device = 3,        // "Re-Q": the output apps play to
    kObjectID_Stream_Output = 4,
    kObjectID_Volume_Output = 5,
    kObjectID_Mute_Output = 6,
    kObjectID_Loopback = 7,      // "Re-Q Loopback": hidden, where Re-Q reads it back
    kObjectID_Stream_Input = 8,
};

// Re-Q's own properties, on the "Re-Q" device. Each is a CFPropertyList.
enum
{
    kReQProperty_Latency = 'ReQl',    // CFNumber, frames: the presentation latency players see
    kReQProperty_RateLock = 'ReQr',   // CFNumber, Hz: the only rate offered, or 0 for any
    kReQProperty_KeyEvent = 'ReQk',   // CFDictionary {seq, direction}: a refused volume key
    kReQProperty_Audible = 'ReQa',    // CFBoolean: whether anything is playing
    kReQProperty_AppsAudible = 'ReQA', // CFArray of {pid, bundle, audible, channels}: who is
    kReQProperty_Routes = 'ReQm',     // CFArray of {pids, lane, width}: apps on their own lanes
    kReQProperty_Version = 'ReQv',    // CFString
};

enum
{
    kChangeAction_Format = 1, // the sample rate and/or channel count
};

#define kDriver_Manufacturer "Re-Q"
#define kBox_UID "ReQ_Box_UID"
#define kBox_Name "Re-Q"
#define kDevice_UID "ReQ_Output_UID"
#define kDevice_Name "Re-Q"
#define kLoopback_UID "ReQ_Loopback_UID"
#define kLoopback_Name "Re-Q Loopback"
#define kDevice_ModelUID "ReQ_ModelUID"
#define kBundle_ID "com.keegan.req.driver"
#define kIcon_Name "ReQ"
#define kClockDomain 0x52655121

#define kMaxChannels 256
#define kMinChannels 1
#define kDefaultChannels 2
// Frames between zero time stamps; also the ring's length. Must be at least 10923.
#define kRingFrames 16384
#define kBytesPerSample 4

// The level the volume control always reports: high, so apps that scale by it
// don't come out quiet, and below 1 so a press up still reads as a change.
static const Float32 kVolume_Fixed = 0.999f;
static const Float32 kVolume_MinDB = -64.0f;
static const Float32 kVolume_MaxDB = 0.0f;

// Anything louder than this is sound; quieter is silence (-80 dBFS).
static const Float32 kAudiblePeak = 1e-4f;
// How long after the last key press the controls settle back.
#define kKeySettleMs 100
// How long sound must be gone before it counts as stopped, and how often
// that's checked.
#define kAudibleHoldMs 150
#define kAudibleTickMs 20

// How long after the speaker layout changes apps are taken to still be playing
// to the old one.
#define kLayoutSettleMs 2000

#define kMaxClients 64
// A set of channels, a bit each from the first.
#define kChannelWords ((kMaxChannels + 63) / 64)

// The loopback carries lanes after the main channels, for apps routed onto
// their own ('ReQm'): room for kLaneApps apps as wide as the output, up to
// kMaxLanes in all (see lane_count).
#define kLaneApps 4
#define kMaxLanes 256
#define kMaxRoutes 16
#define kMaxRoutePids 16
// How long an app takes to move between the mix and its lanes, so a route
// changing is a crossfade rather than a cut.
#define kRouteRampMs 40

static const Float64 kSampleRates[] = {8000, 16000, 24000, 44100, 48000, 88200, 96000,
                                       176400, 192000, 352800, 384000, 705600, 768000};
#define kSampleRateCount (sizeof(kSampleRates) / sizeof(kSampleRates[0]))

//==================================================================================================
#pragma mark State

static pthread_mutex_t gStateMutex = PTHREAD_MUTEX_INITIALIZER;
static UInt32 gRefCount = 0;
static AudioServerPlugInHostRef gHost = NULL;

// Format: "Re-Q"'s, and the loopback's main channels and rate. They're the
// same but for the moment between the host performing a change on one device
// and on the other: each takes it in its own configuration change, so the
// host always finds it changed there.
static Float64 gSampleRate = 48000.0;
static UInt32 gChannels = kDefaultChannels;
static Float64 gLoopbackSampleRate = 48000.0;
static UInt32 gLoopbackChannels = kDefaultChannels;
static Float64 gRequestedSampleRate = 0.0;
static UInt32 gRequestedChannels = 0;
static Float64 gRateLock = 0.0;

// Presentation latency of "Re-Q", in frames.
static UInt32 gLatencyFrames = 0;

// The speaker on each channel, for the preferred layout.
static AudioChannelLabel gLayout[kMaxChannels];

// Volume keys: the last press, and the level and mute the controls report.
// A volume press moves the level for a moment (see take_key); it settles back
// to kVolume_Fixed. The mute stays where it's set.
static UInt64 gKeySeq = 0;
static CFStringRef gKeyDirection = NULL;
static Float32 gVolume = 0.999f;
static UInt32 gMute = 0;
static UInt64 gSettleGeneration = 0;

// Timing, shared so the loopback reads exactly what the output wrote. The
// running counts change under gIOMutex and are read anywhere without it.
static pthread_mutex_t gIOMutex = PTHREAD_MUTEX_INITIALIZER;
static _Atomic UInt32 gOutputIORunning = 0;
static _Atomic UInt32 gLoopbackIORunning = 0;
static Float64 gHostTicksPerFrame = 0.0;
static UInt64 gNumberTimeStamps = 0;
static UInt64 gAnchorHostTime = 0;
// Changes whenever the timeline starts again (a new rate), so the host takes
// the next time stamp as a new timeline rather than a jump in this one.
static UInt64 gTimelineSeed = 1;
// The end of the last block written to the ring. Stored (release) after the
// ring and lanes are written, and loaded (acquire) before the loopback reads
// them, so the reader sees every write up to it.
static _Atomic(Float64) gLastOutputSampleTime = 0.0;

// The ring: kRingFrames of up to kMaxChannels, laid out at the live channel
// count. Allocated once at full size, so a channel change can't leave a reader
// past its end. Each frame is stamped as it's written (see stamp_for), and the
// loopback reads a frame whose stamp isn't its own time as silence.
static Float32* gRing = NULL;
static UInt64* gRingStamps = NULL;

// The lanes: kRingFrames of up to kMaxLanes, laid out at the live lane count
// (allocated once at full size, like the ring), written (added) by routed
// apps at their output time. Each frame is stamped like the ring's: the first
// write for a new time clears it, and the loopback reads a frame whose stamp
// isn't its own time as silence. Nothing depends on the reader clearing them,
// so a skipped or late cycle on either side can't leave a lap-old block to
// play again.
static Float32* gLanes = NULL;
static UInt64* gLaneStamps = NULL;

// Moved on whenever what's in the ring and lanes stops being playable (IO
// starting from cold, a new format), which makes every stamp in them stale at
// once, with nothing cleared.
static _Atomic UInt64 gStampEpoch = 0;
// Sample times stay under 2^52 (a century at 768 kHz); the epoch sits above.
#define kStampEpochShift 52

// Where routed apps go: each route's processes, and its lanes.
struct Route
{
    pid_t pids[kMaxRoutePids];
    UInt32 pidCount;
    UInt32 lane;
    UInt32 width;
};
static struct Route gRoutes[kMaxRoutes];
static UInt32 gRouteCount = 0;
// The routes as they were set, handed back as they are.
static CFArrayRef gRoutesList = NULL;

// Audible: the IO thread records peaks; a timer turns them into edges.
static _Atomic UInt32 gPeakBits = 0;
static bool gAudible = false;
static UInt64 gLastLoud = 0;
// When the channels apps use are counted from, after the layout changes.
static UInt64 gCountFrom = 0;

struct Client
{
    _Atomic UInt32 clientID; // 0 = free
    pid_t pid;
    CFStringRef bundle;
    _Atomic UInt32 peakBits;
    bool audible;
    UInt64 lastLoud;
    // The channels it has put sound on since its IO started or the speaker
    // layout changed: the IO thread adds to loudChannels, and a timer copies
    // it to channels, which is what 'ReQA' reports.
    _Atomic UInt64 loudChannels[kChannelWords];
    UInt64 channels[kChannelWords];
    // Its route: the first lane (-1 for none) and how many.
    _Atomic SInt32 lane;
    _Atomic UInt32 width;
    // Where the IO thread has it, which only the IO thread touches: the lanes
    // it's on (or fading off), and how far onto them it is, 0 (all in the mix)
    // to 1 (all on the lanes).
    SInt32 ioLane;
    UInt32 ioWidth;
    Float32 ioGain;
};
static struct Client gClients[kMaxClients];

static dispatch_source_t gAudibleTimer = NULL;
#if DEBUG
// First call of each IO operation since IO started, for the log.
static _Atomic UInt32 gSeenOperations = 0;
#endif
static dispatch_queue_t gNotifyQueue = NULL;

// Starts the clock's timeline at now. Holds gIOMutex.
static void restart_timeline(void)
{
    gNumberTimeStamps = 0;
    gAnchorHostTime = mach_absolute_time();
    atomic_store_explicit(&gLastOutputSampleTime, 0.0, memory_order_release);
}

// What a ring or lane frame holding sample time `inTime` is stamped with: the
// time + 1 (so 0, never written, is no time), and the epoch it was written in.
static UInt64 stamp_for(UInt64 inTime)
{
    UInt64 theEpoch = atomic_load_explicit(&gStampEpoch, memory_order_acquire);
    return (inTime + 1) | (theEpoch << kStampEpochShift);
}

//==================================================================================================
#pragma mark Prototypes

// The CFPlugIn factory named in Info.plist: the one exported symbol.
__attribute__((visibility("default"))) void* ReQ_Create(CFAllocatorRef inAllocator, CFUUIDRef inRequestedTypeUUID);
static HRESULT ReQ_QueryInterface(void* inDriver, REFIID inUUID, LPVOID* outInterface);
static ULONG ReQ_AddRef(void* inDriver);
static ULONG ReQ_Release(void* inDriver);
static OSStatus ReQ_Initialize(AudioServerPlugInDriverRef inDriver, AudioServerPlugInHostRef inHost);
static OSStatus ReQ_CreateDevice(AudioServerPlugInDriverRef inDriver, CFDictionaryRef inDescription, const AudioServerPlugInClientInfo* inClientInfo, AudioObjectID* outDeviceObjectID);
static OSStatus ReQ_DestroyDevice(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID);
static OSStatus ReQ_AddDeviceClient(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, const AudioServerPlugInClientInfo* inClientInfo);
static OSStatus ReQ_RemoveDeviceClient(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, const AudioServerPlugInClientInfo* inClientInfo);
static OSStatus ReQ_PerformDeviceConfigurationChange(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt64 inChangeAction, void* inChangeInfo);
static OSStatus ReQ_AbortDeviceConfigurationChange(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt64 inChangeAction, void* inChangeInfo);
static Boolean ReQ_HasProperty(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID, pid_t inClientProcessID, const AudioObjectPropertyAddress* inAddress);
static OSStatus ReQ_IsPropertySettable(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID, pid_t inClientProcessID, const AudioObjectPropertyAddress* inAddress, Boolean* outIsSettable);
static OSStatus ReQ_GetPropertyDataSize(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID, pid_t inClientProcessID, const AudioObjectPropertyAddress* inAddress, UInt32 inQualifierDataSize, const void* inQualifierData, UInt32* outDataSize);
static OSStatus ReQ_GetPropertyData(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID, pid_t inClientProcessID, const AudioObjectPropertyAddress* inAddress, UInt32 inQualifierDataSize, const void* inQualifierData, UInt32 inDataSize, UInt32* outDataSize, void* outData);
static OSStatus ReQ_SetPropertyData(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID, pid_t inClientProcessID, const AudioObjectPropertyAddress* inAddress, UInt32 inQualifierDataSize, const void* inQualifierData, UInt32 inDataSize, const void* inData);
static OSStatus ReQ_StartIO(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID);
static OSStatus ReQ_StopIO(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID);
static OSStatus ReQ_GetZeroTimeStamp(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID, Float64* outSampleTime, UInt64* outHostTime, UInt64* outSeed);
static OSStatus ReQ_WillDoIOOperation(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID, UInt32 inOperationID, Boolean* outWillDo, Boolean* outWillDoInPlace);
static OSStatus ReQ_BeginIOOperation(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID, UInt32 inOperationID, UInt32 inIOBufferFrameSize, const AudioServerPlugInIOCycleInfo* inIOCycleInfo);
static OSStatus ReQ_DoIOOperation(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, AudioObjectID inStreamObjectID, UInt32 inClientID, UInt32 inOperationID, UInt32 inIOBufferFrameSize, const AudioServerPlugInIOCycleInfo* inIOCycleInfo, void* ioMainBuffer, void* ioSecondaryBuffer);
static OSStatus ReQ_EndIOOperation(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID, UInt32 inOperationID, UInt32 inIOBufferFrameSize, const AudioServerPlugInIOCycleInfo* inIOCycleInfo);

static AudioServerPlugInDriverInterface gInterface = {
    NULL,
    ReQ_QueryInterface,
    ReQ_AddRef,
    ReQ_Release,
    ReQ_Initialize,
    ReQ_CreateDevice,
    ReQ_DestroyDevice,
    ReQ_AddDeviceClient,
    ReQ_RemoveDeviceClient,
    ReQ_PerformDeviceConfigurationChange,
    ReQ_AbortDeviceConfigurationChange,
    ReQ_HasProperty,
    ReQ_IsPropertySettable,
    ReQ_GetPropertyDataSize,
    ReQ_GetPropertyData,
    ReQ_SetPropertyData,
    ReQ_StartIO,
    ReQ_StopIO,
    ReQ_GetZeroTimeStamp,
    ReQ_WillDoIOOperation,
    ReQ_BeginIOOperation,
    ReQ_DoIOOperation,
    ReQ_EndIOOperation,
};
static AudioServerPlugInDriverInterface* gInterfacePtr = &gInterface;
static AudioServerPlugInDriverRef gDriverRef = &gInterfacePtr;

//==================================================================================================
#pragma mark Helpers

static bool is_device(AudioObjectID inObjectID)
{
    return inObjectID == kObjectID_Device || inObjectID == kObjectID_Loopback;
}

// How many lanes the loopback carries with `inChannels` main channels:
// kLaneApps times as many, at most kMaxLanes.
static UInt32 lane_count(UInt32 inChannels)
{
    return inChannels * kLaneApps < kMaxLanes ? inChannels * kLaneApps : kMaxLanes;
}

// A device's rate and main channels. Read with gStateMutex held, or where a
// stale value does no harm.
static Float64 device_rate(AudioObjectID inDevice)
{
    return inDevice == kObjectID_Loopback ? gLoopbackSampleRate : gSampleRate;
}

static UInt32 device_main_channels(AudioObjectID inDevice)
{
    return inDevice == kObjectID_Loopback ? gLoopbackChannels : gChannels;
}

// How many channels a device carries: the loopback has the lanes too.
static UInt32 device_channels(AudioObjectID inDevice)
{
    UInt32 theMain = device_main_channels(inDevice);
    return inDevice == kObjectID_Loopback ? theMain + lane_count(theMain) : theMain;
}

// The main channels of a loopback `inTotal` wide, or 0 when no count gives it.
static UInt32 loopback_main_channels(UInt32 inTotal)
{
    for (UInt32 theChannels = kMinChannels; theChannels <= kMaxChannels; theChannels++)
    {
        if (theChannels + lane_count(theChannels) == inTotal)
        {
            return theChannels;
        }
    }
    return 0;
}

static bool is_stream(AudioObjectID inObjectID)
{
    return inObjectID == kObjectID_Stream_Output || inObjectID == kObjectID_Stream_Input;
}

static bool is_control(AudioObjectID inObjectID)
{
    return inObjectID == kObjectID_Volume_Output || inObjectID == kObjectID_Mute_Output;
}

static AudioObjectID stream_of(AudioObjectID inDevice)
{
    return inDevice == kObjectID_Device ? kObjectID_Stream_Output : kObjectID_Stream_Input;
}

static AudioObjectPropertyScope scope_of(AudioObjectID inDevice)
{
    return inDevice == kObjectID_Device ? kAudioObjectPropertyScopeOutput : kAudioObjectPropertyScopeInput;
}

static bool scope_matches(AudioObjectID inDevice, AudioObjectPropertyScope inScope)
{
    return inScope == kAudioObjectPropertyScopeGlobal || inScope == scope_of(inDevice);
}

static UInt64 now_ms(void)
{
    static mach_timebase_info_data_t sTimebase;
    if (sTimebase.denom == 0)
    {
        mach_timebase_info(&sTimebase);
    }
    return mach_absolute_time() * sTimebase.numer / sTimebase.denom / 1000000ULL;
}

static bool is_supported_rate(Float64 inRate)
{
    for (UInt32 i = 0; i < kSampleRateCount; i++)
    {
        if (kSampleRates[i] == inRate)
        {
            return true;
        }
    }
    return false;
}

// Whether `inRate` may be chosen now: supported, and the locked one if locked.
static bool is_allowed_rate(Float64 inRate)
{
    return is_supported_rate(inRate) && (gRateLock == 0.0 || gRateLock == inRate);
}

static Float64 host_ticks_per_frame(Float64 inRate)
{
    mach_timebase_info_data_t theTimebase;
    mach_timebase_info(&theTimebase);
    Float64 theHostClockFrequency = (Float64)theTimebase.denom / (Float64)theTimebase.numer * 1000000000.0;
    return theHostClockFrequency / inRate;
}

static void fill_format(AudioStreamBasicDescription* outFormat, Float64 inRate, UInt32 inChannels)
{
    outFormat->mSampleRate = inRate;
    outFormat->mFormatID = kAudioFormatLinearPCM;
    outFormat->mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagsNativeEndian | kAudioFormatFlagIsPacked;
    outFormat->mBytesPerPacket = kBytesPerSample * inChannels;
    outFormat->mFramesPerPacket = 1;
    outFormat->mBytesPerFrame = kBytesPerSample * inChannels;
    outFormat->mChannelsPerFrame = inChannels;
    outFormat->mBitsPerChannel = 8 * kBytesPerSample;
    outFormat->mReserved = 0;
}

static Float32 decibels_from_scalar(Float32 inScalar)
{
    return kVolume_MinDB + inScalar * (kVolume_MaxDB - kVolume_MinDB);
}

static Float32 scalar_from_decibels(Float32 inDecibels)
{
    if (inDecibels <= kVolume_MinDB)
    {
        return 0.0f;
    }
    if (inDecibels >= kVolume_MaxDB)
    {
        return 1.0f;
    }
    return (inDecibels - kVolume_MinDB) / (kVolume_MaxDB - kVolume_MinDB);
}

static void default_layout(void)
{
    for (UInt32 i = 0; i < kMaxChannels; i++)
    {
        gLayout[i] = kAudioChannelLabel_Discrete_0 | i;
    }
    gLayout[0] = kAudioChannelLabel_Left;
    gLayout[1] = kAudioChannelLabel_Right;
}

// Tells the host (and through it every listener) that properties changed.
// Never from the IO thread.
static void notify(AudioObjectID inObjectID, UInt32 inCount, const AudioObjectPropertyAddress* inAddresses)
{
    if (gHost != NULL && inCount > 0)
    {
        gHost->PropertiesChanged(gHost, inObjectID, inCount, inAddresses);
    }
}

static void notify_one(AudioObjectID inObjectID, AudioObjectPropertySelector inSelector)
{
    AudioObjectPropertyAddress theAddress = {inSelector, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
    notify(inObjectID, 1, &theAddress);
}

static void notify_async(AudioObjectID inObjectID, AudioObjectPropertySelector inSelector)
{
    dispatch_async(gNotifyQueue, ^{
      notify_one(inObjectID, inSelector);
    });
}

//==================================================================================================
#pragma mark Storage

static void store_number(CFStringRef inKey, CFNumberType inType, const void* inValue)
{
    CFNumberRef theNumber = CFNumberCreate(NULL, inType, inValue);
    if (theNumber != NULL)
    {
        gHost->WriteToStorage(gHost, inKey, theNumber);
        CFRelease(theNumber);
    }
}

static bool load_number(CFStringRef inKey, CFNumberType inType, void* outValue)
{
    CFPropertyListRef theData = NULL;
    gHost->CopyFromStorage(gHost, inKey, &theData);
    bool theAnswer = false;
    if (theData != NULL)
    {
        if (CFGetTypeID(theData) == CFNumberGetTypeID())
        {
            theAnswer = CFNumberGetValue((CFNumberRef)theData, inType, outValue);
        }
        CFRelease(theData);
    }
    return theAnswer;
}

static void store_layout(void)
{
    CFDataRef theData = CFDataCreate(NULL, (const UInt8*)gLayout, sizeof(gLayout));
    if (theData != NULL)
    {
        gHost->WriteToStorage(gHost, CFSTR("layout"), theData);
        CFRelease(theData);
    }
}

static void load_layout(void)
{
    CFPropertyListRef theData = NULL;
    gHost->CopyFromStorage(gHost, CFSTR("layout"), &theData);
    if (theData != NULL)
    {
        if (CFGetTypeID(theData) == CFDataGetTypeID() && CFDataGetLength((CFDataRef)theData) == sizeof(gLayout))
        {
            memcpy(gLayout, CFDataGetBytePtr((CFDataRef)theData), sizeof(gLayout));
        }
        CFRelease(theData);
    }
}

//==================================================================================================
#pragma mark Audible

static Float32 float_from_bits(UInt32 inBits)
{
    Float32 theValue;
    memcpy(&theValue, &inBits, sizeof(theValue));
    return theValue;
}

static UInt32 bits_from_float(Float32 inValue)
{
    UInt32 theBits;
    memcpy(&theBits, &inValue, sizeof(theBits));
    return theBits;
}

// Raises an atomic peak to at least `inPeak`. Peaks are non-negative, so their
// bits order like the values.
static void raise_peak(_Atomic UInt32* ioPeak, Float32 inPeak)
{
    UInt32 theNew = bits_from_float(inPeak);
    UInt32 theOld = atomic_load_explicit(ioPeak, memory_order_relaxed);
    while (theNew > theOld && !atomic_compare_exchange_weak_explicit(ioPeak, &theOld, theNew, memory_order_relaxed, memory_order_relaxed))
    {
    }
}

static bool has_channel(const UInt64* inChannels, UInt32 inChannel)
{
    return (inChannels[inChannel / 64] >> (inChannel % 64)) & 1;
}

// Adds the channels this block has sound on to a client's. `inPeak` is the
// block's peak. Only channels between the first and last not heard yet are
// looked at, so a client already using every channel costs nothing.
static void raise_channels(_Atomic UInt64* ioChannels, Float32 inPeak, const Float32* inBuffer, UInt32 inFrames, UInt32 inChannels)
{
    if (inPeak <= kAudiblePeak)
    {
        return;
    }
    UInt64 theOld[kChannelWords];
    for (UInt32 w = 0; w < kChannelWords; w++)
    {
        theOld[w] = atomic_load_explicit(&ioChannels[w], memory_order_relaxed);
    }
    UInt32 theFirst = 0;
    UInt32 theEnd = inChannels;
    while (theFirst < theEnd && has_channel(theOld, theFirst))
    {
        theFirst++;
    }
    while (theEnd > theFirst && has_channel(theOld, theEnd - 1))
    {
        theEnd--;
    }
    if (theFirst == theEnd)
    {
        return;
    }
    Float32 thePeaks[kMaxChannels] = {0};
    for (UInt32 f = 0; f < inFrames; f++)
    {
        vDSP_vmaxmg(inBuffer + (size_t)f * inChannels + theFirst, 1, thePeaks, 1, thePeaks, 1, theEnd - theFirst);
    }
    UInt64 theNew[kChannelWords];
    memcpy(theNew, theOld, sizeof(theNew));
    for (UInt32 c = theFirst; c < theEnd; c++)
    {
        theNew[c / 64] |= (UInt64)(thePeaks[c - theFirst] > kAudiblePeak) << (c % 64);
    }
    // Only from the channels it started with: a restart in the meantime wins.
    for (UInt32 w = 0; w < kChannelWords; w++)
    {
        if (theNew[w] != theOld[w])
        {
            atomic_compare_exchange_strong_explicit(&ioChannels[w], &theOld[w], theNew[w], memory_order_relaxed, memory_order_relaxed);
        }
    }
}

// Has a client's channels counted afresh.
static void clear_channels(struct Client* ioClient)
{
    for (UInt32 w = 0; w < kChannelWords; w++)
    {
        atomic_store_explicit(&ioClient->loudChannels[w], 0, memory_order_relaxed);
    }
}

static struct Client* find_client(UInt32 inClientID)
{
    for (UInt32 i = 0; i < kMaxClients; i++)
    {
        if (atomic_load_explicit(&gClients[i].clientID, memory_order_acquire) == inClientID)
        {
            return &gClients[i];
        }
    }
    return NULL;
}

// Puts a client on the lanes of the route its process is in, or none. Called
// with gStateMutex held.
static void route_client(struct Client* ioClient)
{
    SInt32 theLane = -1;
    UInt32 theWidth = 0;
    for (UInt32 i = 0; i < gRouteCount && theLane < 0; i++)
    {
        for (UInt32 j = 0; j < gRoutes[i].pidCount; j++)
        {
            if (gRoutes[i].pids[j] == ioClient->pid)
            {
                theLane = (SInt32)gRoutes[i].lane;
                theWidth = gRoutes[i].width;
                break;
            }
        }
    }
    atomic_store_explicit(&ioClient->width, theWidth, memory_order_relaxed);
    atomic_store_explicit(&ioClient->lane, theLane, memory_order_release);
}

static bool number_value(CFTypeRef inValue, CFNumberType inType, void* outValue)
{
    return inValue != NULL && CFGetTypeID(inValue) == CFNumberGetTypeID() && CFNumberGetValue((CFNumberRef)inValue, inType, outValue);
}

// Reads 'ReQm': an array of {pids: [pid], lane, width}, each route inside
// the lanes. False when it isn't one.
static bool parse_routes(CFPropertyListRef inList, struct Route* outRoutes, UInt32* outCount)
{
    if (inList == NULL || CFGetTypeID(inList) != CFArrayGetTypeID())
    {
        return false;
    }
    CFIndex theCount = CFArrayGetCount((CFArrayRef)inList);
    if (theCount > kMaxRoutes)
    {
        return false;
    }
    for (CFIndex i = 0; i < theCount; i++)
    {
        CFTypeRef theEntry = CFArrayGetValueAtIndex((CFArrayRef)inList, i);
        if (theEntry == NULL || CFGetTypeID(theEntry) != CFDictionaryGetTypeID())
        {
            return false;
        }
        SInt32 theLane = 0;
        SInt32 theWidth = 0;
        CFTypeRef thePids = CFDictionaryGetValue((CFDictionaryRef)theEntry, CFSTR("pids"));
        if (!number_value(CFDictionaryGetValue((CFDictionaryRef)theEntry, CFSTR("lane")), kCFNumberSInt32Type, &theLane)
            || !number_value(CFDictionaryGetValue((CFDictionaryRef)theEntry, CFSTR("width")), kCFNumberSInt32Type, &theWidth)
            || theLane < 0 || theWidth < 1 || theLane + theWidth > kMaxLanes
            || thePids == NULL || CFGetTypeID(thePids) != CFArrayGetTypeID()
            || CFArrayGetCount((CFArrayRef)thePids) > kMaxRoutePids)
        {
            return false;
        }
        struct Route* theRoute = &outRoutes[i];
        theRoute->lane = (UInt32)theLane;
        theRoute->width = (UInt32)theWidth;
        theRoute->pidCount = 0;
        for (CFIndex j = 0; j < CFArrayGetCount((CFArrayRef)thePids); j++)
        {
            SInt32 thePid = 0;
            if (!number_value(CFArrayGetValueAtIndex((CFArrayRef)thePids, j), kCFNumberSInt32Type, &thePid))
            {
                return false;
            }
            theRoute->pids[theRoute->pidCount++] = thePid;
        }
    }
    *outCount = (UInt32)theCount;
    return true;
}

// Turns the peaks the IO thread recorded into audible edges, holding a stop
// for kAudibleHoldMs, takes the channels each client uses, and announces what
// changed.
static void audible_tick(void)
{
    UInt64 theNow = now_ms();
    bool theDeviceChanged = false;
    bool theAppsChanged = false;

    pthread_mutex_lock(&gStateMutex);
    Float32 thePeak = float_from_bits(atomic_exchange_explicit(&gPeakBits, 0, memory_order_relaxed));
#if DEBUG
    static UInt64 sLastLog = 0;
    static Float32 sLoudest = 0.0f;
    sLoudest = thePeak > sLoudest ? thePeak : sLoudest;
    if (theNow - sLastLog >= 1000)
    {
        DebugMsg("mix peak over the last second: %f (audible %d, output IO %u)", sLoudest, (int)gAudible, (unsigned)gOutputIORunning);
        sLastLog = theNow;
        sLoudest = 0.0f;
    }
#endif
    // Routed apps are taken out of the mix, so an app's own peak counts too.
    bool theAnyClientLoud = false;
    for (UInt32 i = 0; i < kMaxClients; i++)
    {
        struct Client* theClient = &gClients[i];
        if (atomic_load_explicit(&theClient->clientID, memory_order_relaxed) == 0)
        {
            continue;
        }
        Float32 theClientPeak = float_from_bits(atomic_exchange_explicit(&theClient->peakBits, 0, memory_order_relaxed));
        if (theClientPeak > kAudiblePeak)
        {
            theClient->lastLoud = theNow;
            theAnyClientLoud = true;
        }
        bool theClientAudible = theClientPeak > kAudiblePeak || (theClient->audible && theNow - theClient->lastLoud < kAudibleHoldMs);
        if (theClientAudible != theClient->audible)
        {
            theClient->audible = theClientAudible;
            theAppsChanged = true;
        }
        if (theNow < gCountFrom)
        {
            clear_channels(theClient);
        }
        for (UInt32 w = 0; w < kChannelWords; w++)
        {
            UInt64 theChannels = atomic_load_explicit(&theClient->loudChannels[w], memory_order_relaxed);
            if (theChannels != theClient->channels[w])
            {
                theClient->channels[w] = theChannels;
                theAppsChanged = true;
            }
        }
    }

    bool theLoud = thePeak > kAudiblePeak || theAnyClientLoud;
    if (theLoud)
    {
        gLastLoud = theNow;
    }
    bool theAudible = theLoud || (gAudible && theNow - gLastLoud < kAudibleHoldMs);
    if (theAudible != gAudible)
    {
        gAudible = theAudible;
        theDeviceChanged = true;
    }
    pthread_mutex_unlock(&gStateMutex);

    if (theDeviceChanged)
    {
        notify_one(kObjectID_Device, kReQProperty_Audible);
    }
    if (theAppsChanged)
    {
        notify_one(kObjectID_Device, kReQProperty_AppsAudible);
    }
}

static void start_audible_timer(void)
{
    gNotifyQueue = dispatch_queue_create("com.keegan.req.driver.notify", DISPATCH_QUEUE_SERIAL);
    gAudibleTimer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, gNotifyQueue);
    dispatch_source_set_timer(gAudibleTimer, dispatch_time(DISPATCH_TIME_NOW, 0), kAudibleTickMs * NSEC_PER_MSEC, 5 * NSEC_PER_MSEC);
    dispatch_source_set_event_handler(gAudibleTimer, ^{
      audible_tick();
    });
    dispatch_resume(gAudibleTimer);
}

static CFArrayRef copy_apps_audible(void)
{
    CFMutableArrayRef theArray = CFArrayCreateMutable(NULL, 0, &kCFTypeArrayCallBacks);
    pthread_mutex_lock(&gStateMutex);
    for (UInt32 i = 0; i < kMaxClients; i++)
    {
        struct Client* theClient = &gClients[i];
        if (atomic_load_explicit(&theClient->clientID, memory_order_relaxed) == 0)
        {
            continue;
        }
        CFMutableDictionaryRef theEntry = CFDictionaryCreateMutable(NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
        SInt32 thePID = theClient->pid;
        CFNumberRef thePIDNumber = CFNumberCreate(NULL, kCFNumberSInt32Type, &thePID);
        CFDictionarySetValue(theEntry, CFSTR("pid"), thePIDNumber);
        CFRelease(thePIDNumber);
        CFDictionarySetValue(theEntry, CFSTR("bundle"), theClient->bundle != NULL ? theClient->bundle : CFSTR(""));
        CFDictionarySetValue(theEntry, CFSTR("audible"), theClient->audible ? kCFBooleanTrue : kCFBooleanFalse);
        // Counted from 1, so the last is the highest.
        SInt32 theChannels = 0;
        CFMutableArrayRef theUsed = CFArrayCreateMutable(NULL, 0, &kCFTypeArrayCallBacks);
        for (UInt32 c = 0; c < kMaxChannels; c++)
        {
            if (has_channel(theClient->channels, c))
            {
                theChannels = (SInt32)c + 1;
                CFNumberRef theNumber = CFNumberCreate(NULL, kCFNumberSInt32Type, &theChannels);
                CFArrayAppendValue(theUsed, theNumber);
                CFRelease(theNumber);
            }
        }
        CFDictionarySetValue(theEntry, CFSTR("used"), theUsed);
        CFRelease(theUsed);
        CFNumberRef theChannelsNumber = CFNumberCreate(NULL, kCFNumberSInt32Type, &theChannels);
        CFDictionarySetValue(theEntry, CFSTR("channels"), theChannelsNumber);
        CFRelease(theChannelsNumber);
        CFArrayAppendValue(theArray, theEntry);
        CFRelease(theEntry);
    }
    pthread_mutex_unlock(&gStateMutex);
    return theArray;
}

//==================================================================================================
#pragma mark Format changes

// Asks the host to change the format (rate and/or channels) on both devices:
// they share the ring, so they change together.
static OSStatus request_format(Float64 inRate, UInt32 inChannels)
{
    if (!is_allowed_rate(inRate) || inChannels < kMinChannels || inChannels > kMaxChannels)
    {
        return kAudioDeviceUnsupportedFormatError;
    }
    pthread_mutex_lock(&gStateMutex);
    bool theChanges = inRate != gSampleRate || inChannels != gChannels || inRate != gLoopbackSampleRate || inChannels != gLoopbackChannels;
    gRequestedSampleRate = inRate;
    gRequestedChannels = inChannels;
    pthread_mutex_unlock(&gStateMutex);
    if (theChanges)
    {
        dispatch_async(dispatch_get_global_queue(DISPATCH_QUEUE_PRIORITY_DEFAULT, 0), ^{
          gHost->RequestDeviceConfigurationChange(gHost, kObjectID_Device, kChangeAction_Format, NULL);
          gHost->RequestDeviceConfigurationChange(gHost, kObjectID_Loopback, kChangeAction_Format, NULL);
        });
    }
    return 0;
}

//==================================================================================================
#pragma mark Factory and IUnknown

__attribute__((visibility("default"))) void* ReQ_Create(CFAllocatorRef inAllocator, CFUUIDRef inRequestedTypeUUID)
{
#pragma unused(inAllocator)
    return CFEqual(inRequestedTypeUUID, kAudioServerPlugInTypeUUID) ? gDriverRef : NULL;
}

static HRESULT ReQ_QueryInterface(void* inDriver, REFIID inUUID, LPVOID* outInterface)
{
    if (inDriver != gDriverRef || outInterface == NULL)
    {
        return kAudioHardwareBadObjectError;
    }
    CFUUIDRef theRequested = CFUUIDCreateFromUUIDBytes(NULL, inUUID);
    if (theRequested == NULL)
    {
        return kAudioHardwareIllegalOperationError;
    }
    HRESULT theAnswer = E_NOINTERFACE;
    if (CFEqual(theRequested, IUnknownUUID) || CFEqual(theRequested, kAudioServerPlugInDriverInterfaceUUID))
    {
        pthread_mutex_lock(&gStateMutex);
        ++gRefCount;
        pthread_mutex_unlock(&gStateMutex);
        *outInterface = gDriverRef;
        theAnswer = 0;
    }
    CFRelease(theRequested);
    return theAnswer;
}

static ULONG ReQ_AddRef(void* inDriver)
{
    if (inDriver != gDriverRef)
    {
        return 0;
    }
    pthread_mutex_lock(&gStateMutex);
    ULONG theAnswer = ++gRefCount;
    pthread_mutex_unlock(&gStateMutex);
    return theAnswer;
}

static ULONG ReQ_Release(void* inDriver)
{
    if (inDriver != gDriverRef)
    {
        return 0;
    }
    pthread_mutex_lock(&gStateMutex);
    if (gRefCount > 0)
    {
        --gRefCount;
    }
    ULONG theAnswer = gRefCount;
    pthread_mutex_unlock(&gStateMutex);
    return theAnswer;
}

//==================================================================================================
#pragma mark Basic operations

static OSStatus ReQ_Initialize(AudioServerPlugInDriverRef inDriver, AudioServerPlugInHostRef inHost)
{
    if (inDriver != gDriverRef)
    {
        return kAudioHardwareBadObjectError;
    }
    gHost = inHost;
    default_layout();

    // What was set last time, so a coreaudiod restart comes back the same.
    Float64 theRate = 0.0;
    if (load_number(CFSTR("sample rate"), kCFNumberFloat64Type, &theRate) && is_supported_rate(theRate))
    {
        gSampleRate = theRate;
    }
    SInt32 theChannels = 0;
    if (load_number(CFSTR("channels"), kCFNumberSInt32Type, &theChannels) && theChannels >= kMinChannels && theChannels <= kMaxChannels)
    {
        gChannels = (UInt32)theChannels;
    }
    load_layout();

    gLoopbackSampleRate = gSampleRate;
    gLoopbackChannels = gChannels;
    gHostTicksPerFrame = host_ticks_per_frame(gSampleRate);
    gRing = calloc((size_t)kRingFrames * kMaxChannels, kBytesPerSample);
    gRingStamps = calloc((size_t)kRingFrames, sizeof(UInt64));
    gLanes = calloc((size_t)kRingFrames * kMaxLanes, kBytesPerSample);
    gLaneStamps = calloc((size_t)kRingFrames, sizeof(UInt64));
    gKeyDirection = CFSTR("none");
    start_audible_timer();
    bool theAllocated = gRing != NULL && gRingStamps != NULL && gLanes != NULL && gLaneStamps != NULL;
    return theAllocated ? 0 : kAudioHardwareUnspecifiedError;
}

static OSStatus ReQ_CreateDevice(AudioServerPlugInDriverRef inDriver, CFDictionaryRef inDescription, const AudioServerPlugInClientInfo* inClientInfo, AudioObjectID* outDeviceObjectID)
{
#pragma unused(inDriver, inDescription, inClientInfo, outDeviceObjectID)
    return kAudioHardwareUnsupportedOperationError;
}

static OSStatus ReQ_DestroyDevice(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID)
{
#pragma unused(inDriver, inDeviceObjectID)
    return kAudioHardwareUnsupportedOperationError;
}

static OSStatus ReQ_AddDeviceClient(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, const AudioServerPlugInClientInfo* inClientInfo)
{
    if (inDriver != gDriverRef || !is_device(inDeviceObjectID))
    {
        return kAudioHardwareBadObjectError;
    }
    // Only apps playing to "Re-Q" are tracked.
    if (inDeviceObjectID != kObjectID_Device || inClientInfo == NULL)
    {
        return 0;
    }
    pthread_mutex_lock(&gStateMutex);
    for (UInt32 i = 0; i < kMaxClients; i++)
    {
        struct Client* theClient = &gClients[i];
        if (atomic_load_explicit(&theClient->clientID, memory_order_relaxed) == 0)
        {
            theClient->pid = inClientInfo->mProcessID;
            theClient->bundle = inClientInfo->mBundleID != NULL ? CFStringCreateCopy(NULL, inClientInfo->mBundleID) : NULL;
            DebugMsg("client %u added: pid %d", (unsigned)inClientInfo->mClientID, (int)inClientInfo->mProcessID);
            atomic_store_explicit(&theClient->peakBits, 0, memory_order_relaxed);
            theClient->audible = false;
            theClient->lastLoud = 0;
            clear_channels(theClient);
            memset(theClient->channels, 0, sizeof(theClient->channels));
            theClient->ioLane = -1;
            theClient->ioWidth = 0;
            theClient->ioGain = 0.0f;
            route_client(theClient);
            atomic_store_explicit(&theClient->clientID, inClientInfo->mClientID, memory_order_release);
            break;
        }
    }
    pthread_mutex_unlock(&gStateMutex);
    notify_async(kObjectID_Device, kReQProperty_AppsAudible);
    return 0;
}

static OSStatus ReQ_RemoveDeviceClient(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, const AudioServerPlugInClientInfo* inClientInfo)
{
    if (inDriver != gDriverRef || !is_device(inDeviceObjectID))
    {
        return kAudioHardwareBadObjectError;
    }
    if (inDeviceObjectID != kObjectID_Device || inClientInfo == NULL)
    {
        return 0;
    }
    pthread_mutex_lock(&gStateMutex);
    struct Client* theClient = find_client(inClientInfo->mClientID);
    if (theClient != NULL)
    {
        atomic_store_explicit(&theClient->clientID, 0, memory_order_release);
        atomic_store_explicit(&theClient->lane, -1, memory_order_relaxed);
        if (theClient->bundle != NULL)
        {
            CFRelease(theClient->bundle);
            theClient->bundle = NULL;
        }
    }
    pthread_mutex_unlock(&gStateMutex);
    notify_async(kObjectID_Device, kReQProperty_AppsAudible);
    return 0;
}

static OSStatus ReQ_PerformDeviceConfigurationChange(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt64 inChangeAction, void* inChangeInfo)
{
#pragma unused(inChangeInfo)
    if (inDriver != gDriverRef || !is_device(inDeviceObjectID))
    {
        return kAudioHardwareBadObjectError;
    }
    if (inChangeAction != kChangeAction_Format)
    {
        return 0;
    }
    // The host has stopped this device's IO. Both devices ask for the change
    // together, and each takes it here, in its own change, so the host finds
    // its format changed whichever it performs first. The clock moves with
    // the first. The host works out and announces the standard properties
    // that changed.
    bool theLoopback = inDeviceObjectID == kObjectID_Loopback;
    pthread_mutex_lock(&gStateMutex);
    Float64* theRate = theLoopback ? &gLoopbackSampleRate : &gSampleRate;
    UInt32* theChannels = theLoopback ? &gLoopbackChannels : &gChannels;
    bool theChanged = false;
    Float64 theTicks = 0.0;
    if (gRequestedSampleRate != 0.0 && gRequestedSampleRate != *theRate && is_allowed_rate(gRequestedSampleRate))
    {
        *theRate = gRequestedSampleRate;
        theTicks = host_ticks_per_frame(gRequestedSampleRate);
        store_number(CFSTR("sample rate"), kCFNumberFloat64Type, &gRequestedSampleRate);
        theChanged = true;
    }
    if (gRequestedChannels != 0 && gRequestedChannels != *theChannels)
    {
        *theChannels = gRequestedChannels;
        SInt32 theStored = (SInt32)gRequestedChannels;
        store_number(CFSTR("channels"), kCFNumberSInt32Type, &theStored);
        theChanged = true;
    }
    pthread_mutex_unlock(&gStateMutex);
    if (theChanged)
    {
        pthread_mutex_lock(&gIOMutex);
        // A new rate starts the clock again from now, on a new timeline,
        // rather than stretching the old one from its anchor. Only the first
        // device to take the rate moves it.
        if (theTicks != 0.0 && theTicks != gHostTicksPerFrame)
        {
            gHostTicksPerFrame = theTicks;
            restart_timeline();
            ++gTimelineSeed;
        }
        pthread_mutex_unlock(&gIOMutex);
        // Stale frames at the old layout would read back as noise.
        atomic_fetch_add_explicit(&gStampEpoch, 1, memory_order_release);
    }
    return 0;
}

static OSStatus ReQ_AbortDeviceConfigurationChange(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt64 inChangeAction, void* inChangeInfo)
{
#pragma unused(inChangeAction, inChangeInfo)
    return (inDriver == gDriverRef && is_device(inDeviceObjectID)) ? 0 : kAudioHardwareBadObjectError;
}

//==================================================================================================
#pragma mark Plug-in properties

static Boolean has_plugin_property(const AudioObjectPropertyAddress* inAddress)
{
    switch (inAddress->mSelector)
    {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
        case kAudioObjectPropertyOwner:
        case kAudioObjectPropertyManufacturer:
        case kAudioObjectPropertyOwnedObjects:
        case kAudioPlugInPropertyBoxList:
        case kAudioPlugInPropertyTranslateUIDToBox:
        case kAudioPlugInPropertyDeviceList:
        case kAudioPlugInPropertyTranslateUIDToDevice:
        case kAudioPlugInPropertyResourceBundle:
            return true;
    }
    return false;
}

static OSStatus get_plugin_property_size(const AudioObjectPropertyAddress* inAddress, UInt32* outDataSize)
{
    switch (inAddress->mSelector)
    {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
            *outDataSize = sizeof(AudioClassID);
            return 0;
        case kAudioObjectPropertyOwner:
        case kAudioPlugInPropertyTranslateUIDToBox:
        case kAudioPlugInPropertyTranslateUIDToDevice:
            *outDataSize = sizeof(AudioObjectID);
            return 0;
        case kAudioObjectPropertyManufacturer:
        case kAudioPlugInPropertyResourceBundle:
            *outDataSize = sizeof(CFStringRef);
            return 0;
        case kAudioObjectPropertyOwnedObjects:
            *outDataSize = 3 * sizeof(AudioObjectID);
            return 0;
        case kAudioPlugInPropertyBoxList:
            *outDataSize = sizeof(AudioObjectID);
            return 0;
        case kAudioPlugInPropertyDeviceList:
            *outDataSize = 2 * sizeof(AudioObjectID);
            return 0;
    }
    return kAudioHardwareUnknownPropertyError;
}

// Copies up to `inDataSize` bytes' worth of `inIDs`.
static void write_ids(const AudioObjectID* inIDs, UInt32 inCount, UInt32 inDataSize, UInt32* outDataSize, void* outData)
{
    UInt32 theCount = inDataSize / sizeof(AudioObjectID);
    if (theCount > inCount)
    {
        theCount = inCount;
    }
    memcpy(outData, inIDs, theCount * sizeof(AudioObjectID));
    *outDataSize = theCount * sizeof(AudioObjectID);
}

static AudioObjectID translate_device_uid(CFStringRef inUID)
{
    if (CFStringCompare(inUID, CFSTR(kDevice_UID), 0) == kCFCompareEqualTo)
    {
        return kObjectID_Device;
    }
    if (CFStringCompare(inUID, CFSTR(kLoopback_UID), 0) == kCFCompareEqualTo)
    {
        return kObjectID_Loopback;
    }
    return kAudioObjectUnknown;
}

static OSStatus get_plugin_property(const AudioObjectPropertyAddress* inAddress, UInt32 inQualifierDataSize, const void* inQualifierData, UInt32 inDataSize, UInt32* outDataSize, void* outData)
{
    switch (inAddress->mSelector)
    {
        case kAudioObjectPropertyBaseClass:
            *(AudioClassID*)outData = kAudioObjectClassID;
            *outDataSize = sizeof(AudioClassID);
            return 0;
        case kAudioObjectPropertyClass:
            *(AudioClassID*)outData = kAudioPlugInClassID;
            *outDataSize = sizeof(AudioClassID);
            return 0;
        case kAudioObjectPropertyOwner:
            *(AudioObjectID*)outData = kAudioObjectUnknown;
            *outDataSize = sizeof(AudioObjectID);
            return 0;
        case kAudioObjectPropertyManufacturer:
            *(CFStringRef*)outData = CFSTR(kDriver_Manufacturer);
            *outDataSize = sizeof(CFStringRef);
            return 0;
        case kAudioObjectPropertyOwnedObjects:
        {
            static const AudioObjectID theIDs[] = {kObjectID_Box, kObjectID_Device, kObjectID_Loopback};
            write_ids(theIDs, 3, inDataSize, outDataSize, outData);
            return 0;
        }
        case kAudioPlugInPropertyBoxList:
        {
            static const AudioObjectID theIDs[] = {kObjectID_Box};
            write_ids(theIDs, 1, inDataSize, outDataSize, outData);
            return 0;
        }
        case kAudioPlugInPropertyTranslateUIDToBox:
            if (inQualifierDataSize != sizeof(CFStringRef) || inQualifierData == NULL)
            {
                return kAudioHardwareBadPropertySizeError;
            }
            *(AudioObjectID*)outData = CFStringCompare(*(CFStringRef*)inQualifierData, CFSTR(kBox_UID), 0) == kCFCompareEqualTo ? kObjectID_Box : kAudioObjectUnknown;
            *outDataSize = sizeof(AudioObjectID);
            return 0;
        case kAudioPlugInPropertyDeviceList:
        {
            static const AudioObjectID theIDs[] = {kObjectID_Device, kObjectID_Loopback};
            write_ids(theIDs, 2, inDataSize, outDataSize, outData);
            return 0;
        }
        case kAudioPlugInPropertyTranslateUIDToDevice:
            if (inQualifierDataSize != sizeof(CFStringRef) || inQualifierData == NULL)
            {
                return kAudioHardwareBadPropertySizeError;
            }
            *(AudioObjectID*)outData = translate_device_uid(*(CFStringRef*)inQualifierData);
            *outDataSize = sizeof(AudioObjectID);
            return 0;
        case kAudioPlugInPropertyResourceBundle:
            *(CFStringRef*)outData = CFSTR("");
            *outDataSize = sizeof(CFStringRef);
            return 0;
    }
    return kAudioHardwareUnknownPropertyError;
}

//==================================================================================================
#pragma mark Box properties

static Boolean has_box_property(const AudioObjectPropertyAddress* inAddress)
{
    switch (inAddress->mSelector)
    {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
        case kAudioObjectPropertyOwner:
        case kAudioObjectPropertyName:
        case kAudioObjectPropertyModelName:
        case kAudioObjectPropertyManufacturer:
        case kAudioObjectPropertyOwnedObjects:
        case kAudioBoxPropertyBoxUID:
        case kAudioBoxPropertyTransportType:
        case kAudioBoxPropertyHasAudio:
        case kAudioBoxPropertyHasVideo:
        case kAudioBoxPropertyHasMIDI:
        case kAudioBoxPropertyIsProtected:
        case kAudioBoxPropertyAcquired:
        case kAudioBoxPropertyAcquisitionFailed:
        case kAudioBoxPropertyDeviceList:
            return true;
    }
    return false;
}

static OSStatus get_box_property_size(const AudioObjectPropertyAddress* inAddress, UInt32* outDataSize)
{
    switch (inAddress->mSelector)
    {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
            *outDataSize = sizeof(AudioClassID);
            return 0;
        case kAudioObjectPropertyOwner:
            *outDataSize = sizeof(AudioObjectID);
            return 0;
        case kAudioObjectPropertyName:
        case kAudioObjectPropertyModelName:
        case kAudioObjectPropertyManufacturer:
        case kAudioBoxPropertyBoxUID:
            *outDataSize = sizeof(CFStringRef);
            return 0;
        case kAudioObjectPropertyOwnedObjects:
            *outDataSize = 0;
            return 0;
        case kAudioBoxPropertyTransportType:
        case kAudioBoxPropertyHasAudio:
        case kAudioBoxPropertyHasVideo:
        case kAudioBoxPropertyHasMIDI:
        case kAudioBoxPropertyIsProtected:
        case kAudioBoxPropertyAcquired:
        case kAudioBoxPropertyAcquisitionFailed:
            *outDataSize = sizeof(UInt32);
            return 0;
        case kAudioBoxPropertyDeviceList:
            *outDataSize = 2 * sizeof(AudioObjectID);
            return 0;
    }
    return kAudioHardwareUnknownPropertyError;
}

static OSStatus get_box_property(const AudioObjectPropertyAddress* inAddress, UInt32 inDataSize, UInt32* outDataSize, void* outData)
{
    switch (inAddress->mSelector)
    {
        case kAudioObjectPropertyBaseClass:
            *(AudioClassID*)outData = kAudioObjectClassID;
            *outDataSize = sizeof(AudioClassID);
            return 0;
        case kAudioObjectPropertyClass:
            *(AudioClassID*)outData = kAudioBoxClassID;
            *outDataSize = sizeof(AudioClassID);
            return 0;
        case kAudioObjectPropertyOwner:
            *(AudioObjectID*)outData = kObjectID_PlugIn;
            *outDataSize = sizeof(AudioObjectID);
            return 0;
        case kAudioObjectPropertyName:
        case kAudioObjectPropertyModelName:
            *(CFStringRef*)outData = CFSTR(kBox_Name);
            *outDataSize = sizeof(CFStringRef);
            return 0;
        case kAudioObjectPropertyManufacturer:
            *(CFStringRef*)outData = CFSTR(kDriver_Manufacturer);
            *outDataSize = sizeof(CFStringRef);
            return 0;
        case kAudioObjectPropertyOwnedObjects:
            *outDataSize = 0;
            return 0;
        case kAudioBoxPropertyBoxUID:
            *(CFStringRef*)outData = CFSTR(kBox_UID);
            *outDataSize = sizeof(CFStringRef);
            return 0;
        case kAudioBoxPropertyTransportType:
            *(UInt32*)outData = kAudioDeviceTransportTypeVirtual;
            *outDataSize = sizeof(UInt32);
            return 0;
        case kAudioBoxPropertyHasAudio:
        case kAudioBoxPropertyAcquired:
            *(UInt32*)outData = 1;
            *outDataSize = sizeof(UInt32);
            return 0;
        case kAudioBoxPropertyHasVideo:
        case kAudioBoxPropertyHasMIDI:
        case kAudioBoxPropertyIsProtected:
        case kAudioBoxPropertyAcquisitionFailed:
            *(UInt32*)outData = 0;
            *outDataSize = sizeof(UInt32);
            return 0;
        case kAudioBoxPropertyDeviceList:
        {
            static const AudioObjectID theIDs[] = {kObjectID_Device, kObjectID_Loopback};
            write_ids(theIDs, 2, inDataSize, outDataSize, outData);
            return 0;
        }
    }
    return kAudioHardwareUnknownPropertyError;
}

//==================================================================================================
#pragma mark Device properties

static const AudioServerPlugInCustomPropertyInfo kCustomProperties[] = {
    {kReQProperty_Latency, kAudioServerPlugInCustomPropertyDataTypeCFPropertyList, kAudioServerPlugInCustomPropertyDataTypeNone},
    {kReQProperty_RateLock, kAudioServerPlugInCustomPropertyDataTypeCFPropertyList, kAudioServerPlugInCustomPropertyDataTypeNone},
    {kReQProperty_KeyEvent, kAudioServerPlugInCustomPropertyDataTypeCFPropertyList, kAudioServerPlugInCustomPropertyDataTypeNone},
    {kReQProperty_Audible, kAudioServerPlugInCustomPropertyDataTypeCFPropertyList, kAudioServerPlugInCustomPropertyDataTypeNone},
    {kReQProperty_AppsAudible, kAudioServerPlugInCustomPropertyDataTypeCFPropertyList, kAudioServerPlugInCustomPropertyDataTypeNone},
    {kReQProperty_Routes, kAudioServerPlugInCustomPropertyDataTypeCFPropertyList, kAudioServerPlugInCustomPropertyDataTypeNone},
    {kReQProperty_Version, kAudioServerPlugInCustomPropertyDataTypeCFPropertyList, kAudioServerPlugInCustomPropertyDataTypeNone},
};
#define kCustomPropertyCount (sizeof(kCustomProperties) / sizeof(kCustomProperties[0]))

static bool is_custom(AudioObjectPropertySelector inSelector)
{
    for (UInt32 i = 0; i < kCustomPropertyCount; i++)
    {
        if (kCustomProperties[i].mSelector == inSelector)
        {
            return true;
        }
    }
    return false;
}

static Boolean has_device_property(AudioObjectID inObjectID, const AudioObjectPropertyAddress* inAddress)
{
    switch (inAddress->mSelector)
    {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
        case kAudioObjectPropertyOwner:
        case kAudioObjectPropertyName:
        case kAudioObjectPropertyManufacturer:
        case kAudioObjectPropertyOwnedObjects:
        case kAudioDevicePropertyDeviceUID:
        case kAudioDevicePropertyModelUID:
        case kAudioDevicePropertyTransportType:
        case kAudioDevicePropertyRelatedDevices:
        case kAudioDevicePropertyClockDomain:
        case kAudioDevicePropertyDeviceIsAlive:
        case kAudioDevicePropertyDeviceIsRunning:
        case kAudioDevicePropertyDeviceCanBeDefaultDevice:
        case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice:
        case kAudioObjectPropertyControlList:
        case kAudioDevicePropertyNominalSampleRate:
        case kAudioDevicePropertyAvailableNominalSampleRates:
        case kAudioDevicePropertyIsHidden:
        case kAudioDevicePropertyZeroTimeStampPeriod:
        case kAudioDevicePropertyClockIsStable:
        case kAudioDevicePropertyIcon:
            return true;
        case kAudioDevicePropertyLatency:
        case kAudioDevicePropertySafetyOffset:
        case kAudioDevicePropertyStreams:
        case kAudioDevicePropertyPreferredChannelsForStereo:
        case kAudioDevicePropertyPreferredChannelLayout:
            return scope_matches(inObjectID, inAddress->mScope);
        case kAudioObjectPropertyCustomPropertyInfoList:
            return inObjectID == kObjectID_Device;
    }
    return inObjectID == kObjectID_Device && is_custom(inAddress->mSelector);
}

static OSStatus is_device_property_settable(AudioObjectID inObjectID, const AudioObjectPropertyAddress* inAddress, Boolean* outIsSettable)
{
    if (!has_device_property(inObjectID, inAddress))
    {
        return kAudioHardwareUnknownPropertyError;
    }
    switch (inAddress->mSelector)
    {
        case kAudioDevicePropertyNominalSampleRate:
        case kAudioDevicePropertyPreferredChannelLayout:
        case kReQProperty_Latency:
        case kReQProperty_RateLock:
        case kReQProperty_Routes:
            *outIsSettable = true;
            break;
        default:
            *outIsSettable = false;
            break;
    }
    return 0;
}

static UInt32 layout_size(UInt32 inChannels)
{
    return (UInt32)(offsetof(AudioChannelLayout, mChannelDescriptions) + inChannels * sizeof(AudioChannelDescription));
}

// Whether the rate lock hides every other rate from `inObjectID`: it does
// from what apps see, but not from the hidden loopback or its stream, which
// only Re-Q reads and which still refuse any other rate. The host can build a
// device's rates from its stream's formats, so both list them all.
static bool rates_locked(AudioObjectID inObjectID)
{
    return gRateLock != 0.0 && inObjectID != kObjectID_Loopback && inObjectID != kObjectID_Stream_Input;
}

static UInt32 allowed_rate_count(bool inLocked)
{
    return inLocked ? 1 : (UInt32)kSampleRateCount;
}

static OSStatus get_device_property_size(AudioObjectID inObjectID, const AudioObjectPropertyAddress* inAddress, UInt32* outDataSize)
{
    switch (inAddress->mSelector)
    {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
            *outDataSize = sizeof(AudioClassID);
            return 0;
        case kAudioObjectPropertyOwner:
        case kAudioDevicePropertyRelatedDevices:
            *outDataSize = sizeof(AudioObjectID) * (inAddress->mSelector == kAudioDevicePropertyRelatedDevices ? 2 : 1);
            return 0;
        case kAudioObjectPropertyName:
        case kAudioObjectPropertyManufacturer:
        case kAudioDevicePropertyDeviceUID:
        case kAudioDevicePropertyModelUID:
            *outDataSize = sizeof(CFStringRef);
            return 0;
        case kAudioDevicePropertyIcon:
            *outDataSize = sizeof(CFURLRef);
            return 0;
        case kAudioObjectPropertyOwnedObjects:
        {
            UInt32 theCount = 0;
            if (scope_matches(inObjectID, inAddress->mScope))
            {
                theCount = inObjectID == kObjectID_Device ? 3 : 1;
            }
            *outDataSize = theCount * sizeof(AudioObjectID);
            return 0;
        }
        case kAudioDevicePropertyStreams:
            *outDataSize = scope_matches(inObjectID, inAddress->mScope) ? sizeof(AudioObjectID) : 0;
            return 0;
        case kAudioObjectPropertyControlList:
            *outDataSize = inObjectID == kObjectID_Device ? 2 * sizeof(AudioObjectID) : 0;
            return 0;
        case kAudioDevicePropertyTransportType:
        case kAudioDevicePropertyClockDomain:
        case kAudioDevicePropertyDeviceIsAlive:
        case kAudioDevicePropertyDeviceIsRunning:
        case kAudioDevicePropertyDeviceCanBeDefaultDevice:
        case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice:
        case kAudioDevicePropertyLatency:
        case kAudioDevicePropertySafetyOffset:
        case kAudioDevicePropertyIsHidden:
        case kAudioDevicePropertyZeroTimeStampPeriod:
        case kAudioDevicePropertyClockIsStable:
            *outDataSize = sizeof(UInt32);
            return 0;
        case kAudioDevicePropertyNominalSampleRate:
            *outDataSize = sizeof(Float64);
            return 0;
        case kAudioDevicePropertyAvailableNominalSampleRates:
            pthread_mutex_lock(&gStateMutex);
            *outDataSize = allowed_rate_count(rates_locked(inObjectID)) * sizeof(AudioValueRange);
            pthread_mutex_unlock(&gStateMutex);
            return 0;
        case kAudioDevicePropertyPreferredChannelsForStereo:
            *outDataSize = 2 * sizeof(UInt32);
            return 0;
        case kAudioDevicePropertyPreferredChannelLayout:
            pthread_mutex_lock(&gStateMutex);
            *outDataSize = layout_size(device_channels(inObjectID));
            pthread_mutex_unlock(&gStateMutex);
            return 0;
        case kAudioObjectPropertyCustomPropertyInfoList:
            *outDataSize = (UInt32)sizeof(kCustomProperties);
            return 0;
    }
    if (inObjectID == kObjectID_Device && is_custom(inAddress->mSelector))
    {
        *outDataSize = sizeof(CFPropertyListRef);
        return 0;
    }
    return kAudioHardwareUnknownPropertyError;
}

static CFPropertyListRef copy_custom_property(AudioObjectPropertySelector inSelector)
{
    CFPropertyListRef theAnswer = NULL;
    switch (inSelector)
    {
        case kReQProperty_Latency:
        {
            pthread_mutex_lock(&gStateMutex);
            SInt32 theFrames = (SInt32)gLatencyFrames;
            pthread_mutex_unlock(&gStateMutex);
            theAnswer = CFNumberCreate(NULL, kCFNumberSInt32Type, &theFrames);
            break;
        }
        case kReQProperty_RateLock:
        {
            pthread_mutex_lock(&gStateMutex);
            Float64 theRate = gRateLock;
            pthread_mutex_unlock(&gStateMutex);
            theAnswer = CFNumberCreate(NULL, kCFNumberFloat64Type, &theRate);
            break;
        }
        case kReQProperty_KeyEvent:
        {
            CFMutableDictionaryRef theEvent = CFDictionaryCreateMutable(NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
            pthread_mutex_lock(&gStateMutex);
            SInt64 theSeq = (SInt64)gKeySeq;
            CFNumberRef theSeqNumber = CFNumberCreate(NULL, kCFNumberSInt64Type, &theSeq);
            CFDictionarySetValue(theEvent, CFSTR("seq"), theSeqNumber);
            CFDictionarySetValue(theEvent, CFSTR("direction"), gKeyDirection);
            // Where the mute is now, so a listener can follow it rather than
            // toggle and drift.
            CFDictionarySetValue(theEvent, CFSTR("muted"), gMute != 0 ? kCFBooleanTrue : kCFBooleanFalse);
            pthread_mutex_unlock(&gStateMutex);
            CFRelease(theSeqNumber);
            theAnswer = theEvent;
            break;
        }
        case kReQProperty_Audible:
            pthread_mutex_lock(&gStateMutex);
            theAnswer = CFRetain(gAudible ? kCFBooleanTrue : kCFBooleanFalse);
            pthread_mutex_unlock(&gStateMutex);
            break;
        case kReQProperty_AppsAudible:
            theAnswer = copy_apps_audible();
            break;
        case kReQProperty_Routes:
            pthread_mutex_lock(&gStateMutex);
            theAnswer = gRoutesList != NULL ? CFRetain(gRoutesList) : CFArrayCreate(NULL, NULL, 0, &kCFTypeArrayCallBacks);
            pthread_mutex_unlock(&gStateMutex);
            break;
        case kReQProperty_Version:
            theAnswer = CFSTR(REQ_VERSION);
            CFRetain(theAnswer);
            break;
    }
    return theAnswer;
}

static OSStatus get_device_property(AudioObjectID inObjectID, const AudioObjectPropertyAddress* inAddress, UInt32 inDataSize, UInt32* outDataSize, void* outData)
{
    bool theOutput = inObjectID == kObjectID_Device;
    switch (inAddress->mSelector)
    {
        case kAudioObjectPropertyBaseClass:
            *(AudioClassID*)outData = kAudioObjectClassID;
            *outDataSize = sizeof(AudioClassID);
            return 0;
        case kAudioObjectPropertyClass:
            *(AudioClassID*)outData = kAudioDeviceClassID;
            *outDataSize = sizeof(AudioClassID);
            return 0;
        case kAudioObjectPropertyOwner:
            *(AudioObjectID*)outData = kObjectID_Box;
            *outDataSize = sizeof(AudioObjectID);
            return 0;
        case kAudioObjectPropertyName:
            *(CFStringRef*)outData = theOutput ? CFSTR(kDevice_Name) : CFSTR(kLoopback_Name);
            *outDataSize = sizeof(CFStringRef);
            return 0;
        case kAudioObjectPropertyManufacturer:
            *(CFStringRef*)outData = CFSTR(kDriver_Manufacturer);
            *outDataSize = sizeof(CFStringRef);
            return 0;
        case kAudioDevicePropertyDeviceUID:
            *(CFStringRef*)outData = theOutput ? CFSTR(kDevice_UID) : CFSTR(kLoopback_UID);
            *outDataSize = sizeof(CFStringRef);
            return 0;
        case kAudioDevicePropertyModelUID:
            *(CFStringRef*)outData = CFSTR(kDevice_ModelUID);
            *outDataSize = sizeof(CFStringRef);
            return 0;
        case kAudioDevicePropertyIcon:
        {
            // Re-Q's icon, from the bundle's Resources. The caller releases it.
            CFBundleRef theBundle = CFBundleGetBundleWithIdentifier(CFSTR(kBundle_ID));
            CFURLRef theURL = theBundle != NULL ? CFBundleCopyResourceURL(theBundle, CFSTR(kIcon_Name), CFSTR("icns"), NULL) : NULL;
            if (theURL == NULL)
            {
                return kAudioHardwareUnspecifiedError;
            }
            *(CFURLRef*)outData = theURL;
            *outDataSize = sizeof(CFURLRef);
            return 0;
        }
        case kAudioObjectPropertyOwnedObjects:
        {
            if (!scope_matches(inObjectID, inAddress->mScope))
            {
                *outDataSize = 0;
                return 0;
            }
            if (theOutput)
            {
                static const AudioObjectID theIDs[] = {kObjectID_Stream_Output, kObjectID_Volume_Output, kObjectID_Mute_Output};
                write_ids(theIDs, 3, inDataSize, outDataSize, outData);
            }
            else
            {
                static const AudioObjectID theIDs[] = {kObjectID_Stream_Input};
                write_ids(theIDs, 1, inDataSize, outDataSize, outData);
            }
            return 0;
        }
        case kAudioDevicePropertyStreams:
        {
            if (!scope_matches(inObjectID, inAddress->mScope))
            {
                *outDataSize = 0;
                return 0;
            }
            AudioObjectID theStream = stream_of(inObjectID);
            write_ids(&theStream, 1, inDataSize, outDataSize, outData);
            return 0;
        }
        case kAudioObjectPropertyControlList:
        {
            if (!theOutput)
            {
                *outDataSize = 0;
                return 0;
            }
            static const AudioObjectID theIDs[] = {kObjectID_Volume_Output, kObjectID_Mute_Output};
            write_ids(theIDs, 2, inDataSize, outDataSize, outData);
            return 0;
        }
        case kAudioDevicePropertyRelatedDevices:
        {
            static const AudioObjectID theIDs[] = {kObjectID_Device, kObjectID_Loopback};
            write_ids(theIDs, 2, inDataSize, outDataSize, outData);
            return 0;
        }
        case kAudioDevicePropertyTransportType:
            *(UInt32*)outData = kAudioDeviceTransportTypeVirtual;
            *outDataSize = sizeof(UInt32);
            return 0;
        case kAudioDevicePropertyClockDomain:
            *(UInt32*)outData = kClockDomain;
            *outDataSize = sizeof(UInt32);
            return 0;
        case kAudioDevicePropertyDeviceIsAlive:
        case kAudioDevicePropertyClockIsStable:
            *(UInt32*)outData = 1;
            *outDataSize = sizeof(UInt32);
            return 0;
        case kAudioDevicePropertyDeviceIsRunning:
            *(UInt32*)outData = atomic_load_explicit(theOutput ? &gOutputIORunning : &gLoopbackIORunning, memory_order_relaxed) > 0;
            *outDataSize = sizeof(UInt32);
            return 0;
        case kAudioDevicePropertyDeviceCanBeDefaultDevice:
        case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice:
            // Only the output: the loopback is Re-Q's alone.
            *(UInt32*)outData = theOutput;
            *outDataSize = sizeof(UInt32);
            return 0;
        case kAudioDevicePropertyLatency:
            pthread_mutex_lock(&gStateMutex);
            *(UInt32*)outData = theOutput ? gLatencyFrames : 0;
            pthread_mutex_unlock(&gStateMutex);
            *outDataSize = sizeof(UInt32);
            return 0;
        case kAudioDevicePropertySafetyOffset:
            *(UInt32*)outData = 0;
            *outDataSize = sizeof(UInt32);
            return 0;
        case kAudioDevicePropertyNominalSampleRate:
            pthread_mutex_lock(&gStateMutex);
            *(Float64*)outData = device_rate(inObjectID);
            pthread_mutex_unlock(&gStateMutex);
            *outDataSize = sizeof(Float64);
            return 0;
        case kAudioDevicePropertyAvailableNominalSampleRates:
        {
            pthread_mutex_lock(&gStateMutex);
            UInt32 theCount = inDataSize / sizeof(AudioValueRange);
            AudioValueRange* theRanges = (AudioValueRange*)outData;
            UInt32 theWritten = 0;
            for (UInt32 i = 0; i < kSampleRateCount && theWritten < theCount; i++)
            {
                if (!rates_locked(inObjectID) || kSampleRates[i] == gRateLock)
                {
                    theRanges[theWritten].mMinimum = kSampleRates[i];
                    theRanges[theWritten].mMaximum = kSampleRates[i];
                    theWritten++;
                }
            }
            pthread_mutex_unlock(&gStateMutex);
            *outDataSize = theWritten * sizeof(AudioValueRange);
            return 0;
        }
        case kAudioDevicePropertyIsHidden:
            *(UInt32*)outData = theOutput ? 0 : 1;
            *outDataSize = sizeof(UInt32);
            return 0;
        case kAudioDevicePropertyZeroTimeStampPeriod:
            *(UInt32*)outData = kRingFrames;
            *outDataSize = sizeof(UInt32);
            return 0;
        case kAudioDevicePropertyPreferredChannelsForStereo:
        {
            UInt32 theChannels[2] = {1, 2};
            UInt32 theSize = inDataSize < sizeof(theChannels) ? inDataSize : (UInt32)sizeof(theChannels);
            memcpy(outData, theChannels, theSize);
            *outDataSize = theSize;
            return 0;
        }
        case kAudioDevicePropertyPreferredChannelLayout:
        {
            pthread_mutex_lock(&gStateMutex);
            UInt32 theChannels = device_channels(inObjectID);
            if (inDataSize < layout_size(theChannels))
            {
                pthread_mutex_unlock(&gStateMutex);
                return kAudioHardwareBadPropertySizeError;
            }
            AudioChannelLayout* theLayout = (AudioChannelLayout*)outData;
            theLayout->mChannelLayoutTag = kAudioChannelLayoutTag_UseChannelDescriptions;
            theLayout->mChannelBitmap = 0;
            theLayout->mNumberChannelDescriptions = theChannels;
            for (UInt32 i = 0; i < theChannels; i++)
            {
                // The loopback's lanes after the speakers are plain channels.
                theLayout->mChannelDescriptions[i].mChannelLabel = i < device_main_channels(inObjectID) ? gLayout[i] : (kAudioChannelLabel_Discrete_0 | i);
                theLayout->mChannelDescriptions[i].mChannelFlags = 0;
                theLayout->mChannelDescriptions[i].mCoordinates[0] = 0;
                theLayout->mChannelDescriptions[i].mCoordinates[1] = 0;
                theLayout->mChannelDescriptions[i].mCoordinates[2] = 0;
            }
            pthread_mutex_unlock(&gStateMutex);
            *outDataSize = layout_size(theChannels);
            return 0;
        }
        case kAudioObjectPropertyCustomPropertyInfoList:
        {
            UInt32 theSize = inDataSize < sizeof(kCustomProperties) ? inDataSize : (UInt32)sizeof(kCustomProperties);
            theSize -= theSize % sizeof(AudioServerPlugInCustomPropertyInfo);
            memcpy(outData, kCustomProperties, theSize);
            *outDataSize = theSize;
            return 0;
        }
    }
    if (theOutput && is_custom(inAddress->mSelector))
    {
        if (inDataSize < sizeof(CFPropertyListRef))
        {
            return kAudioHardwareBadPropertySizeError;
        }
        *(CFPropertyListRef*)outData = copy_custom_property(inAddress->mSelector);
        *outDataSize = sizeof(CFPropertyListRef);
        return 0;
    }
    return kAudioHardwareUnknownPropertyError;
}

static bool number_from_plist(const void* inData, UInt32 inDataSize, CFNumberType inType, void* outValue)
{
    if (inDataSize < sizeof(CFPropertyListRef))
    {
        return false;
    }
    CFPropertyListRef theValue = *(CFPropertyListRef*)inData;
    return theValue != NULL && CFGetTypeID(theValue) == CFNumberGetTypeID() && CFNumberGetValue((CFNumberRef)theValue, inType, outValue);
}

static OSStatus set_device_property(AudioObjectID inObjectID, const AudioObjectPropertyAddress* inAddress, UInt32 inDataSize, const void* inData, UInt32* outNumberPropertiesChanged, AudioObjectPropertyAddress outChangedAddresses[2])
{
    switch (inAddress->mSelector)
    {
        case kAudioDevicePropertyNominalSampleRate:
        {
            if (inDataSize != sizeof(Float64))
            {
                return kAudioHardwareBadPropertySizeError;
            }
            pthread_mutex_lock(&gStateMutex);
            UInt32 theChannels = device_main_channels(inObjectID);
            pthread_mutex_unlock(&gStateMutex);
            return request_format(*(const Float64*)inData, theChannels);
        }
        case kAudioDevicePropertyPreferredChannelLayout:
        {
            if (inDataSize < offsetof(AudioChannelLayout, mChannelDescriptions))
            {
                return kAudioHardwareBadPropertySizeError;
            }
            const AudioChannelLayout* theLayout = (const AudioChannelLayout*)inData;
            if (theLayout->mChannelLayoutTag != kAudioChannelLayoutTag_UseChannelDescriptions || inDataSize < layout_size(theLayout->mNumberChannelDescriptions))
            {
                return kAudioHardwareIllegalOperationError;
            }
            pthread_mutex_lock(&gStateMutex);
            UInt32 theCount = theLayout->mNumberChannelDescriptions < kMaxChannels ? theLayout->mNumberChannelDescriptions : kMaxChannels;
            bool theMoved = false;
            for (UInt32 i = 0; i < theCount; i++)
            {
                theMoved |= gLayout[i] != theLayout->mChannelDescriptions[i].mChannelLabel;
                gLayout[i] = theLayout->mChannelDescriptions[i].mChannelLabel;
            }
            // An app plays the same speakers on other channels now. What it
            // used until now goes at once, so nothing reads it as the new
            // layout's.
            if (theMoved)
            {
                gCountFrom = now_ms() + kLayoutSettleMs;
                for (UInt32 i = 0; i < kMaxClients; i++)
                {
                    clear_channels(&gClients[i]);
                    memset(gClients[i].channels, 0, sizeof(gClients[i].channels));
                }
                notify_async(kObjectID_Device, kReQProperty_AppsAudible);
            }
            store_layout();
            pthread_mutex_unlock(&gStateMutex);
            outChangedAddresses[0] = (AudioObjectPropertyAddress){kAudioDevicePropertyPreferredChannelLayout, inAddress->mScope, kAudioObjectPropertyElementMain};
            *outNumberPropertiesChanged = 1;
            // The loopback reads the same speakers.
            AudioObjectID theOther = inObjectID == kObjectID_Device ? kObjectID_Loopback : kObjectID_Device;
            AudioObjectPropertyAddress theOtherAddress = {kAudioDevicePropertyPreferredChannelLayout, scope_of(theOther), kAudioObjectPropertyElementMain};
            dispatch_async(gNotifyQueue, ^{
              notify(theOther, 1, &theOtherAddress);
            });
            return 0;
        }
        case kReQProperty_Latency:
        {
            SInt32 theFrames = 0;
            if (inObjectID != kObjectID_Device || !number_from_plist(inData, inDataSize, kCFNumberSInt32Type, &theFrames) || theFrames < 0)
            {
                return kAudioHardwareIllegalOperationError;
            }
            pthread_mutex_lock(&gStateMutex);
            bool theChanged = gLatencyFrames != (UInt32)theFrames;
            gLatencyFrames = (UInt32)theFrames;
            pthread_mutex_unlock(&gStateMutex);
            if (theChanged)
            {
                outChangedAddresses[0] = (AudioObjectPropertyAddress){kReQProperty_Latency, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
                outChangedAddresses[1] = (AudioObjectPropertyAddress){kAudioDevicePropertyLatency, kAudioObjectPropertyScopeOutput, kAudioObjectPropertyElementMain};
                *outNumberPropertiesChanged = 2;
            }
            return 0;
        }
        case kReQProperty_Routes:
        {
            if (inObjectID != kObjectID_Device || inDataSize < sizeof(CFPropertyListRef))
            {
                return kAudioHardwareIllegalOperationError;
            }
            CFPropertyListRef theList = *(CFPropertyListRef*)inData;
            struct Route theRoutes[kMaxRoutes];
            UInt32 theCount = 0;
            if (!parse_routes(theList, theRoutes, &theCount))
            {
                return kAudioHardwareIllegalOperationError;
            }
            pthread_mutex_lock(&gStateMutex);
            memcpy(gRoutes, theRoutes, sizeof(struct Route) * theCount);
            gRouteCount = theCount;
            if (gRoutesList != NULL)
            {
                CFRelease(gRoutesList);
            }
            gRoutesList = CFArrayCreateCopy(NULL, (CFArrayRef)theList);
            for (UInt32 i = 0; i < kMaxClients; i++)
            {
                if (atomic_load_explicit(&gClients[i].clientID, memory_order_relaxed) != 0)
                {
                    route_client(&gClients[i]);
                }
            }
            pthread_mutex_unlock(&gStateMutex);
            outChangedAddresses[0] = (AudioObjectPropertyAddress){kReQProperty_Routes, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
            *outNumberPropertiesChanged = 1;
            return 0;
        }
        case kReQProperty_RateLock:
        {
            Float64 theRate = 0.0;
            if (inObjectID != kObjectID_Device || !number_from_plist(inData, inDataSize, kCFNumberFloat64Type, &theRate) || (theRate != 0.0 && !is_supported_rate(theRate)))
            {
                return kAudioHardwareIllegalOperationError;
            }
            pthread_mutex_lock(&gStateMutex);
            bool theChanged = gRateLock != theRate;
            gRateLock = theRate;
            Float64 theCurrent = gSampleRate;
            UInt32 theChannels = gChannels;
            pthread_mutex_unlock(&gStateMutex);
            if (theChanged)
            {
                outChangedAddresses[0] = (AudioObjectPropertyAddress){kReQProperty_RateLock, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
                outChangedAddresses[1] = (AudioObjectPropertyAddress){kAudioDevicePropertyAvailableNominalSampleRates, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
                *outNumberPropertiesChanged = 2;
                dispatch_async(gNotifyQueue, ^{
                  static const AudioObjectPropertyAddress theFormats[2] = {
                      {kAudioStreamPropertyAvailablePhysicalFormats, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain},
                      {kAudioStreamPropertyAvailableVirtualFormats, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain},
                  };
                  notify(kObjectID_Stream_Output, 2, theFormats);
                });
                // Locking to another rate moves there.
                if (theRate != 0.0 && theRate != theCurrent)
                {
                    request_format(theRate, theChannels);
                }
            }
            return 0;
        }
    }
    return kAudioHardwareUnknownPropertyError;
}

//==================================================================================================
#pragma mark Stream properties

static Boolean has_stream_property(const AudioObjectPropertyAddress* inAddress)
{
    switch (inAddress->mSelector)
    {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
        case kAudioObjectPropertyOwner:
        case kAudioObjectPropertyOwnedObjects:
        case kAudioObjectPropertyName:
        case kAudioStreamPropertyIsActive:
        case kAudioStreamPropertyDirection:
        case kAudioStreamPropertyTerminalType:
        case kAudioStreamPropertyStartingChannel:
        case kAudioStreamPropertyLatency:
        case kAudioStreamPropertyVirtualFormat:
        case kAudioStreamPropertyPhysicalFormat:
        case kAudioStreamPropertyAvailableVirtualFormats:
        case kAudioStreamPropertyAvailablePhysicalFormats:
            return true;
    }
    return false;
}

static OSStatus is_stream_property_settable(const AudioObjectPropertyAddress* inAddress, Boolean* outIsSettable)
{
    if (!has_stream_property(inAddress))
    {
        return kAudioHardwareUnknownPropertyError;
    }
    switch (inAddress->mSelector)
    {
        case kAudioStreamPropertyVirtualFormat:
        case kAudioStreamPropertyPhysicalFormat:
            *outIsSettable = true;
            break;
        default:
            *outIsSettable = false;
            break;
    }
    return 0;
}

static OSStatus get_stream_property_size(AudioObjectID inObjectID, const AudioObjectPropertyAddress* inAddress, UInt32* outDataSize)
{
    switch (inAddress->mSelector)
    {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
            *outDataSize = sizeof(AudioClassID);
            return 0;
        case kAudioObjectPropertyOwner:
            *outDataSize = sizeof(AudioObjectID);
            return 0;
        case kAudioObjectPropertyOwnedObjects:
            *outDataSize = 0;
            return 0;
        case kAudioObjectPropertyName:
            *outDataSize = sizeof(CFStringRef);
            return 0;
        case kAudioStreamPropertyIsActive:
        case kAudioStreamPropertyDirection:
        case kAudioStreamPropertyTerminalType:
        case kAudioStreamPropertyStartingChannel:
        case kAudioStreamPropertyLatency:
            *outDataSize = sizeof(UInt32);
            return 0;
        case kAudioStreamPropertyVirtualFormat:
        case kAudioStreamPropertyPhysicalFormat:
            *outDataSize = sizeof(AudioStreamBasicDescription);
            return 0;
        case kAudioStreamPropertyAvailableVirtualFormats:
        case kAudioStreamPropertyAvailablePhysicalFormats:
            pthread_mutex_lock(&gStateMutex);
            *outDataSize = kMaxChannels * allowed_rate_count(rates_locked(inObjectID)) * sizeof(AudioStreamRangedDescription);
            pthread_mutex_unlock(&gStateMutex);
            return 0;
    }
    return kAudioHardwareUnknownPropertyError;
}

static OSStatus get_stream_property(AudioObjectID inObjectID, const AudioObjectPropertyAddress* inAddress, UInt32 inDataSize, UInt32* outDataSize, void* outData)
{
    bool theOutput = inObjectID == kObjectID_Stream_Output;
    switch (inAddress->mSelector)
    {
        case kAudioObjectPropertyBaseClass:
            *(AudioClassID*)outData = kAudioObjectClassID;
            *outDataSize = sizeof(AudioClassID);
            return 0;
        case kAudioObjectPropertyClass:
            *(AudioClassID*)outData = kAudioStreamClassID;
            *outDataSize = sizeof(AudioClassID);
            return 0;
        case kAudioObjectPropertyOwner:
            *(AudioObjectID*)outData = theOutput ? kObjectID_Device : kObjectID_Loopback;
            *outDataSize = sizeof(AudioObjectID);
            return 0;
        case kAudioObjectPropertyOwnedObjects:
            *outDataSize = 0;
            return 0;
        case kAudioObjectPropertyName:
            *(CFStringRef*)outData = theOutput ? CFSTR("Re-Q Output") : CFSTR("Re-Q Loopback");
            *outDataSize = sizeof(CFStringRef);
            return 0;
        case kAudioStreamPropertyIsActive:
            *(UInt32*)outData = 1;
            *outDataSize = sizeof(UInt32);
            return 0;
        case kAudioStreamPropertyDirection:
            *(UInt32*)outData = theOutput ? 0 : 1;
            *outDataSize = sizeof(UInt32);
            return 0;
        case kAudioStreamPropertyTerminalType:
            *(UInt32*)outData = theOutput ? kAudioStreamTerminalTypeSpeaker : kAudioStreamTerminalTypeMicrophone;
            *outDataSize = sizeof(UInt32);
            return 0;
        case kAudioStreamPropertyStartingChannel:
            *(UInt32*)outData = 1;
            *outDataSize = sizeof(UInt32);
            return 0;
        case kAudioStreamPropertyLatency:
            *(UInt32*)outData = 0;
            *outDataSize = sizeof(UInt32);
            return 0;
        case kAudioStreamPropertyVirtualFormat:
        case kAudioStreamPropertyPhysicalFormat:
            if (inDataSize < sizeof(AudioStreamBasicDescription))
            {
                return kAudioHardwareBadPropertySizeError;
            }
            pthread_mutex_lock(&gStateMutex);
            fill_format((AudioStreamBasicDescription*)outData, theOutput ? gSampleRate : gLoopbackSampleRate, theOutput ? gChannels : gLoopbackChannels + lane_count(gLoopbackChannels));
            pthread_mutex_unlock(&gStateMutex);
            *outDataSize = sizeof(AudioStreamBasicDescription);
            return 0;
        case kAudioStreamPropertyAvailableVirtualFormats:
        case kAudioStreamPropertyAvailablePhysicalFormats:
        {
            // Every channel count at every allowed rate, each rate exact (a
            // range reads as its bottom end in Audio MIDI Setup).
            UInt32 theCount = inDataSize / sizeof(AudioStreamRangedDescription);
            AudioStreamRangedDescription* theFormats = (AudioStreamRangedDescription*)outData;
            UInt32 theWritten = 0;
            pthread_mutex_lock(&gStateMutex);
            for (UInt32 theChannels = kMinChannels; theChannels <= kMaxChannels && theWritten < theCount; theChannels++)
            {
                for (UInt32 i = 0; i < kSampleRateCount && theWritten < theCount; i++)
                {
                    if (rates_locked(inObjectID) && kSampleRates[i] != gRateLock)
                    {
                        continue;
                    }
                    // The loopback carries the lanes after the main channels.
                    fill_format(&theFormats[theWritten].mFormat, kSampleRates[i], theOutput ? theChannels : theChannels + lane_count(theChannels));
                    theFormats[theWritten].mSampleRateRange.mMinimum = kSampleRates[i];
                    theFormats[theWritten].mSampleRateRange.mMaximum = kSampleRates[i];
                    theWritten++;
                }
            }
            pthread_mutex_unlock(&gStateMutex);
            *outDataSize = theWritten * sizeof(AudioStreamRangedDescription);
            return 0;
        }
    }
    return kAudioHardwareUnknownPropertyError;
}

static OSStatus set_stream_property(AudioObjectID inObjectID, const AudioObjectPropertyAddress* inAddress, UInt32 inDataSize, const void* inData)
{
    switch (inAddress->mSelector)
    {
        case kAudioStreamPropertyVirtualFormat:
        case kAudioStreamPropertyPhysicalFormat:
        {
            if (inDataSize != sizeof(AudioStreamBasicDescription))
            {
                return kAudioHardwareBadPropertySizeError;
            }
            const AudioStreamBasicDescription* theFormat = (const AudioStreamBasicDescription*)inData;
            if (theFormat->mFormatID != kAudioFormatLinearPCM || theFormat->mBitsPerChannel != 8 * kBytesPerSample || (theFormat->mFormatFlags & kAudioFormatFlagIsFloat) == 0)
            {
                return kAudioDeviceUnsupportedFormatError;
            }
            // The loopback's lanes aren't channels anyone chooses.
            UInt32 theChannels = theFormat->mChannelsPerFrame;
            if (inObjectID == kObjectID_Stream_Input)
            {
                theChannels = loopback_main_channels(theChannels);
                if (theChannels == 0)
                {
                    return kAudioDeviceUnsupportedFormatError;
                }
            }
            return request_format(theFormat->mSampleRate, theChannels);
        }
    }
    return kAudioHardwareUnknownPropertyError;
}

//==================================================================================================
#pragma mark Control properties

static Boolean has_control_property(AudioObjectID inObjectID, const AudioObjectPropertyAddress* inAddress)
{
    switch (inAddress->mSelector)
    {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
        case kAudioObjectPropertyOwner:
        case kAudioObjectPropertyOwnedObjects:
        case kAudioControlPropertyScope:
        case kAudioControlPropertyElement:
            return true;
        case kAudioLevelControlPropertyScalarValue:
        case kAudioLevelControlPropertyDecibelValue:
        case kAudioLevelControlPropertyDecibelRange:
        case kAudioLevelControlPropertyConvertScalarToDecibels:
        case kAudioLevelControlPropertyConvertDecibelsToScalar:
            return inObjectID == kObjectID_Volume_Output;
        case kAudioBooleanControlPropertyValue:
            return inObjectID == kObjectID_Mute_Output;
    }
    return false;
}

static OSStatus is_control_property_settable(AudioObjectID inObjectID, const AudioObjectPropertyAddress* inAddress, Boolean* outIsSettable)
{
    if (!has_control_property(inObjectID, inAddress))
    {
        return kAudioHardwareUnknownPropertyError;
    }
    switch (inAddress->mSelector)
    {
        // Settable so the keys try: every try is refused and reported.
        case kAudioLevelControlPropertyScalarValue:
        case kAudioLevelControlPropertyDecibelValue:
        case kAudioBooleanControlPropertyValue:
            *outIsSettable = true;
            break;
        default:
            *outIsSettable = false;
            break;
    }
    return 0;
}

static OSStatus get_control_property_size(AudioObjectID inObjectID, const AudioObjectPropertyAddress* inAddress, UInt32* outDataSize)
{
    if (!has_control_property(inObjectID, inAddress))
    {
        return kAudioHardwareUnknownPropertyError;
    }
    switch (inAddress->mSelector)
    {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
            *outDataSize = sizeof(AudioClassID);
            return 0;
        case kAudioObjectPropertyOwner:
            *outDataSize = sizeof(AudioObjectID);
            return 0;
        case kAudioObjectPropertyOwnedObjects:
            *outDataSize = 0;
            return 0;
        case kAudioControlPropertyScope:
            *outDataSize = sizeof(AudioObjectPropertyScope);
            return 0;
        case kAudioControlPropertyElement:
            *outDataSize = sizeof(AudioObjectPropertyElement);
            return 0;
        case kAudioLevelControlPropertyScalarValue:
        case kAudioLevelControlPropertyDecibelValue:
        case kAudioLevelControlPropertyConvertScalarToDecibels:
        case kAudioLevelControlPropertyConvertDecibelsToScalar:
            *outDataSize = sizeof(Float32);
            return 0;
        case kAudioLevelControlPropertyDecibelRange:
            *outDataSize = sizeof(AudioValueRange);
            return 0;
        case kAudioBooleanControlPropertyValue:
            *outDataSize = sizeof(UInt32);
            return 0;
    }
    return kAudioHardwareUnknownPropertyError;
}

static OSStatus get_control_property(AudioObjectID inObjectID, const AudioObjectPropertyAddress* inAddress, UInt32 inDataSize, UInt32* outDataSize, void* outData)
{
    bool theVolume = inObjectID == kObjectID_Volume_Output;
    switch (inAddress->mSelector)
    {
        case kAudioObjectPropertyBaseClass:
            *(AudioClassID*)outData = theVolume ? kAudioLevelControlClassID : kAudioBooleanControlClassID;
            *outDataSize = sizeof(AudioClassID);
            return 0;
        case kAudioObjectPropertyClass:
            *(AudioClassID*)outData = theVolume ? kAudioVolumeControlClassID : kAudioMuteControlClassID;
            *outDataSize = sizeof(AudioClassID);
            return 0;
        case kAudioObjectPropertyOwner:
            *(AudioObjectID*)outData = kObjectID_Device;
            *outDataSize = sizeof(AudioObjectID);
            return 0;
        case kAudioObjectPropertyOwnedObjects:
            *outDataSize = 0;
            return 0;
        case kAudioControlPropertyScope:
            *(AudioObjectPropertyScope*)outData = kAudioObjectPropertyScopeOutput;
            *outDataSize = sizeof(AudioObjectPropertyScope);
            return 0;
        case kAudioControlPropertyElement:
            *(AudioObjectPropertyElement*)outData = kAudioObjectPropertyElementMain;
            *outDataSize = sizeof(AudioObjectPropertyElement);
            return 0;
        case kAudioLevelControlPropertyScalarValue:
            pthread_mutex_lock(&gStateMutex);
            *(Float32*)outData = gVolume;
            pthread_mutex_unlock(&gStateMutex);
            *outDataSize = sizeof(Float32);
            return 0;
        case kAudioLevelControlPropertyDecibelValue:
            pthread_mutex_lock(&gStateMutex);
            *(Float32*)outData = decibels_from_scalar(gVolume);
            pthread_mutex_unlock(&gStateMutex);
            *outDataSize = sizeof(Float32);
            return 0;
        case kAudioLevelControlPropertyDecibelRange:
            ((AudioValueRange*)outData)->mMinimum = kVolume_MinDB;
            ((AudioValueRange*)outData)->mMaximum = kVolume_MaxDB;
            *outDataSize = sizeof(AudioValueRange);
            return 0;
        case kAudioLevelControlPropertyConvertScalarToDecibels:
            if (inDataSize < sizeof(Float32))
            {
                return kAudioHardwareBadPropertySizeError;
            }
            *(Float32*)outData = decibels_from_scalar(*(Float32*)outData);
            *outDataSize = sizeof(Float32);
            return 0;
        case kAudioLevelControlPropertyConvertDecibelsToScalar:
            if (inDataSize < sizeof(Float32))
            {
                return kAudioHardwareBadPropertySizeError;
            }
            *(Float32*)outData = scalar_from_decibels(*(Float32*)outData);
            *outDataSize = sizeof(Float32);
            return 0;
        case kAudioBooleanControlPropertyValue:
            pthread_mutex_lock(&gStateMutex);
            *(UInt32*)outData = gMute;
            pthread_mutex_unlock(&gStateMutex);
            *outDataSize = sizeof(UInt32);
            return 0;
    }
    return kAudioHardwareUnknownPropertyError;
}

static const AudioObjectPropertyAddress kLevelAddresses[2] = {
    {kAudioLevelControlPropertyScalarValue, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain},
    {kAudioLevelControlPropertyDecibelValue, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain},
};
static const AudioObjectPropertyAddress kMuteAddress = {kAudioBooleanControlPropertyValue, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};

// A volume or mute key. macOS steps each press from the value it last saw
// change, so the control really takes the new value for a moment - and that
// change is announced - before settling back to kVolume_Fixed (unmuted)
// kKeySettleMs after the last press, announced again. Only that settle is a
// change macOS reads back; announcing an unchanged value isn't. The press is
// reported as a key event. The audio is never touched either way.
static OSStatus take_key(AudioObjectID inControl, CFStringRef inDirection, Float32 inVolume, UInt32 inMute)
{
    pthread_mutex_lock(&gStateMutex);
    gKeySeq++;
    gKeyDirection = inDirection;
    gVolume = inVolume;
    gMute = inMute;
    UInt64 theGeneration = ++gSettleGeneration;
    pthread_mutex_unlock(&gStateMutex);
    DebugMsg("key %s", CFStringGetCStringPtr(inDirection, kCFStringEncodingUTF8));
    bool theVolume = inControl == kObjectID_Volume_Output;
    dispatch_async(gNotifyQueue, ^{
      if (theVolume)
      {
          notify(kObjectID_Volume_Output, 2, kLevelAddresses);
      }
      else
      {
          notify(kObjectID_Mute_Output, 1, &kMuteAddress);
      }
      notify_one(kObjectID_Device, kReQProperty_KeyEvent);
    });
    // The level settles back, unless another press came in meanwhile, so the
    // next key steps from the fixed level. The mute stays where it was set:
    // it's Re-Q's mute, and macOS shows and toggles it from there.
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, kKeySettleMs * NSEC_PER_MSEC), gNotifyQueue, ^{
      pthread_mutex_lock(&gStateMutex);
      bool theLatest = theGeneration == gSettleGeneration;
      bool theLevelMoved = gVolume != kVolume_Fixed;
      if (theLatest)
      {
          gVolume = kVolume_Fixed;
      }
      pthread_mutex_unlock(&gStateMutex);
      if (theLatest && theLevelMoved)
      {
          notify(kObjectID_Volume_Output, 2, kLevelAddresses);
      }
    });
    return 0;
}

static OSStatus set_control_property(AudioObjectID inObjectID, const AudioObjectPropertyAddress* inAddress, UInt32 inDataSize, const void* inData)
{
    switch (inAddress->mSelector)
    {
        case kAudioLevelControlPropertyScalarValue:
        case kAudioLevelControlPropertyDecibelValue:
        {
            if (inObjectID != kObjectID_Volume_Output || inDataSize != sizeof(Float32))
            {
                return kAudioHardwareBadPropertySizeError;
            }
            Float32 theRequested = *(const Float32*)inData;
            if (inAddress->mSelector == kAudioLevelControlPropertyDecibelValue)
            {
                theRequested = scalar_from_decibels(theRequested);
            }
            // Against where macOS stepped from: the level as it stands, which
            // a press moments ago may still hold. At either end the step
            // can't move it, so the end says which way.
            pthread_mutex_lock(&gStateMutex);
            Float32 theCurrent = gVolume;
            UInt32 theMute = gMute;
            pthread_mutex_unlock(&gStateMutex);
            CFStringRef theDirection = NULL;
            if (theRequested > theCurrent || (theRequested == theCurrent && theRequested >= 1.0f))
            {
                theDirection = CFSTR("up");
            }
            else if (theRequested < theCurrent || theRequested <= 0.0f)
            {
                theDirection = CFSTR("down");
            }
            if (theDirection == NULL)
            {
                return 0;
            }
            return take_key(inObjectID, theDirection, theRequested, theMute);
        }
        case kAudioBooleanControlPropertyValue:
        {
            if (inObjectID != kObjectID_Mute_Output || inDataSize != sizeof(UInt32))
            {
                return kAudioHardwareBadPropertySizeError;
            }
            // Any change is a press of the mute key (or the menu bar's mute),
            // and the mute stays as set: pressing again unmutes.
            UInt32 theRequested = *(const UInt32*)inData != 0;
            pthread_mutex_lock(&gStateMutex);
            UInt32 theCurrent = gMute;
            Float32 theVolume = gVolume;
            pthread_mutex_unlock(&gStateMutex);
            if (theRequested == theCurrent)
            {
                return 0;
            }
            return take_key(inObjectID, CFSTR("mute"), theVolume, theRequested);
        }
    }
    return kAudioHardwareUnknownPropertyError;
}

//==================================================================================================
#pragma mark Property dispatch

static Boolean ReQ_HasProperty(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID, pid_t inClientProcessID, const AudioObjectPropertyAddress* inAddress)
{
#pragma unused(inClientProcessID)
    if (inDriver != gDriverRef || inAddress == NULL)
    {
        return false;
    }
    if (inObjectID == kObjectID_PlugIn)
    {
        return has_plugin_property(inAddress);
    }
    if (inObjectID == kObjectID_Box)
    {
        return has_box_property(inAddress);
    }
    if (is_device(inObjectID))
    {
        return has_device_property(inObjectID, inAddress);
    }
    if (is_stream(inObjectID))
    {
        return has_stream_property(inAddress);
    }
    if (is_control(inObjectID))
    {
        return has_control_property(inObjectID, inAddress);
    }
    return false;
}

static OSStatus ReQ_IsPropertySettable(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID, pid_t inClientProcessID, const AudioObjectPropertyAddress* inAddress, Boolean* outIsSettable)
{
#pragma unused(inClientProcessID)
    if (inDriver != gDriverRef)
    {
        return kAudioHardwareBadObjectError;
    }
    if (inAddress == NULL || outIsSettable == NULL)
    {
        return kAudioHardwareIllegalOperationError;
    }
    if (inObjectID == kObjectID_PlugIn)
    {
        *outIsSettable = false;
        return has_plugin_property(inAddress) ? 0 : kAudioHardwareUnknownPropertyError;
    }
    if (inObjectID == kObjectID_Box)
    {
        *outIsSettable = false;
        return has_box_property(inAddress) ? 0 : kAudioHardwareUnknownPropertyError;
    }
    if (is_device(inObjectID))
    {
        return is_device_property_settable(inObjectID, inAddress, outIsSettable);
    }
    if (is_stream(inObjectID))
    {
        return is_stream_property_settable(inAddress, outIsSettable);
    }
    if (is_control(inObjectID))
    {
        return is_control_property_settable(inObjectID, inAddress, outIsSettable);
    }
    return kAudioHardwareBadObjectError;
}

static OSStatus ReQ_GetPropertyDataSize(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID, pid_t inClientProcessID, const AudioObjectPropertyAddress* inAddress, UInt32 inQualifierDataSize, const void* inQualifierData, UInt32* outDataSize)
{
#pragma unused(inClientProcessID, inQualifierDataSize, inQualifierData)
    if (inDriver != gDriverRef)
    {
        return kAudioHardwareBadObjectError;
    }
    if (inAddress == NULL || outDataSize == NULL)
    {
        return kAudioHardwareIllegalOperationError;
    }
    if (inObjectID == kObjectID_PlugIn)
    {
        return get_plugin_property_size(inAddress, outDataSize);
    }
    if (inObjectID == kObjectID_Box)
    {
        return get_box_property_size(inAddress, outDataSize);
    }
    if (is_device(inObjectID))
    {
        return get_device_property_size(inObjectID, inAddress, outDataSize);
    }
    if (is_stream(inObjectID))
    {
        return get_stream_property_size(inObjectID, inAddress, outDataSize);
    }
    if (is_control(inObjectID))
    {
        return get_control_property_size(inObjectID, inAddress, outDataSize);
    }
    return kAudioHardwareBadObjectError;
}

static OSStatus ReQ_GetPropertyData(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID, pid_t inClientProcessID, const AudioObjectPropertyAddress* inAddress, UInt32 inQualifierDataSize, const void* inQualifierData, UInt32 inDataSize, UInt32* outDataSize, void* outData)
{
#pragma unused(inClientProcessID)
    if (inDriver != gDriverRef)
    {
        return kAudioHardwareBadObjectError;
    }
    if (inAddress == NULL || outDataSize == NULL || outData == NULL)
    {
        return kAudioHardwareIllegalOperationError;
    }

    // Every property is at least this big; the variable-length ones check
    // their own sizes.
    UInt32 theNeeded = 0;
    OSStatus theSizeAnswer = ReQ_GetPropertyDataSize(inDriver, inObjectID, inClientProcessID, inAddress, inQualifierDataSize, inQualifierData, &theNeeded);
    if (theSizeAnswer != 0)
    {
        return theSizeAnswer;
    }
    if (theNeeded <= sizeof(Float64) && inDataSize < theNeeded)
    {
        return kAudioHardwareBadPropertySizeError;
    }

    if (inObjectID == kObjectID_PlugIn)
    {
        return get_plugin_property(inAddress, inQualifierDataSize, inQualifierData, inDataSize, outDataSize, outData);
    }
    if (inObjectID == kObjectID_Box)
    {
        return get_box_property(inAddress, inDataSize, outDataSize, outData);
    }
    if (is_device(inObjectID))
    {
        return get_device_property(inObjectID, inAddress, inDataSize, outDataSize, outData);
    }
    if (is_stream(inObjectID))
    {
        return get_stream_property(inObjectID, inAddress, inDataSize, outDataSize, outData);
    }
    if (is_control(inObjectID))
    {
        return get_control_property(inObjectID, inAddress, inDataSize, outDataSize, outData);
    }
    return kAudioHardwareBadObjectError;
}

static OSStatus ReQ_SetPropertyData(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID, pid_t inClientProcessID, const AudioObjectPropertyAddress* inAddress, UInt32 inQualifierDataSize, const void* inQualifierData, UInt32 inDataSize, const void* inData)
{
#pragma unused(inClientProcessID, inQualifierDataSize, inQualifierData)
    if (inDriver != gDriverRef)
    {
        return kAudioHardwareBadObjectError;
    }
    if (inAddress == NULL || inData == NULL)
    {
        return kAudioHardwareIllegalOperationError;
    }
    UInt32 theChangedCount = 0;
    AudioObjectPropertyAddress theChanged[2];
    OSStatus theAnswer = kAudioHardwareUnknownPropertyError;
    if (is_device(inObjectID))
    {
        theAnswer = set_device_property(inObjectID, inAddress, inDataSize, inData, &theChangedCount, theChanged);
    }
    else if (is_stream(inObjectID))
    {
        theAnswer = set_stream_property(inObjectID, inAddress, inDataSize, inData);
    }
    else if (is_control(inObjectID))
    {
        theAnswer = set_control_property(inObjectID, inAddress, inDataSize, inData);
    }
    else if (inObjectID != kObjectID_PlugIn && inObjectID != kObjectID_Box)
    {
        theAnswer = kAudioHardwareBadObjectError;
    }
    if (theAnswer == 0 && theChangedCount > 0)
    {
        notify(inObjectID, theChangedCount, theChanged);
    }
    return theAnswer;
}

//==================================================================================================
#pragma mark IO

static OSStatus ReQ_StartIO(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID)
{
    if (inDriver != gDriverRef || !is_device(inDeviceObjectID))
    {
        return kAudioHardwareBadObjectError;
    }
    // A client starting to play counts its channels afresh.
    struct Client* theClient = inDeviceObjectID == kObjectID_Device ? find_client(inClientID) : NULL;
    if (theClient != NULL)
    {
        clear_channels(theClient);
    }
    pthread_mutex_lock(&gIOMutex);
    // The first IO on either device starts the shared clock, with nothing in
    // the ring or lanes playable.
    if (atomic_load(&gOutputIORunning) == 0 && atomic_load(&gLoopbackIORunning) == 0)
    {
        restart_timeline();
        atomic_fetch_add_explicit(&gStampEpoch, 1, memory_order_release);
    }
#if DEBUG
    atomic_store(&gSeenOperations, 0);
#endif
    DebugMsg("StartIO on device %u", (unsigned)inDeviceObjectID);
    atomic_fetch_add(inDeviceObjectID == kObjectID_Device ? &gOutputIORunning : &gLoopbackIORunning, 1);
    pthread_mutex_unlock(&gIOMutex);
    return 0;
}

static OSStatus ReQ_StopIO(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID)
{
#pragma unused(inClientID)
    if (inDriver != gDriverRef || !is_device(inDeviceObjectID))
    {
        return kAudioHardwareBadObjectError;
    }
    pthread_mutex_lock(&gIOMutex);
    _Atomic UInt32* theRunning = inDeviceObjectID == kObjectID_Device ? &gOutputIORunning : &gLoopbackIORunning;
    if (atomic_load(theRunning) > 0)
    {
        atomic_fetch_sub(theRunning, 1);
    }
    pthread_mutex_unlock(&gIOMutex);
    return 0;
}

static OSStatus ReQ_GetZeroTimeStamp(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID, Float64* outSampleTime, UInt64* outHostTime, UInt64* outSeed)
{
#pragma unused(inClientID)
    if (inDriver != gDriverRef || !is_device(inDeviceObjectID))
    {
        return kAudioHardwareBadObjectError;
    }
    // A time stamp every kRingFrames frames of host time, from the anchor.
    pthread_mutex_lock(&gIOMutex);
    UInt64 theCurrentHostTime = mach_absolute_time();
    Float64 theHostTicksPerRing = gHostTicksPerFrame * (Float64)kRingFrames;
    Float64 theNextHostTime = (Float64)gAnchorHostTime + (Float64)(gNumberTimeStamps + 1) * theHostTicksPerRing;
    if (theNextHostTime <= (Float64)theCurrentHostTime)
    {
        ++gNumberTimeStamps;
    }
    *outSampleTime = (Float64)(gNumberTimeStamps * kRingFrames);
    *outHostTime = gAnchorHostTime + (UInt64)((Float64)gNumberTimeStamps * theHostTicksPerRing);
    *outSeed = gTimelineSeed;
    pthread_mutex_unlock(&gIOMutex);
    return 0;
}

static OSStatus ReQ_WillDoIOOperation(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID, UInt32 inOperationID, Boolean* outWillDo, Boolean* outWillDoInPlace)
{
#pragma unused(inClientID)
    if (inDriver != gDriverRef || !is_device(inDeviceObjectID))
    {
        return kAudioHardwareBadObjectError;
    }
    bool theWillDo = false;
    switch (inOperationID)
    {
        case kAudioServerPlugInIOOperationWriteMix:
        case kAudioServerPlugInIOOperationProcessOutput:
            theWillDo = inDeviceObjectID == kObjectID_Device;
            break;
        case kAudioServerPlugInIOOperationReadInput:
            theWillDo = inDeviceObjectID == kObjectID_Loopback;
            break;
    }
    if (outWillDo != NULL)
    {
        *outWillDo = theWillDo;
    }
    if (outWillDoInPlace != NULL)
    {
        *outWillDoInPlace = true;
    }
    return 0;
}

static OSStatus ReQ_BeginIOOperation(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID, UInt32 inOperationID, UInt32 inIOBufferFrameSize, const AudioServerPlugInIOCycleInfo* inIOCycleInfo)
{
#pragma unused(inClientID, inOperationID, inIOBufferFrameSize, inIOCycleInfo)
    return (inDriver == gDriverRef && is_device(inDeviceObjectID)) ? 0 : kAudioHardwareBadObjectError;
}

#if DEBUG
static UInt32 operation_bit(UInt32 inOperationID)
{
    switch (inOperationID)
    {
        case kAudioServerPlugInIOOperationWriteMix: return 1;
        case kAudioServerPlugInIOOperationProcessOutput: return 2;
        case kAudioServerPlugInIOOperationReadInput: return 4;
    }
    return 0;
}
#endif

static Float32 block_peak(const Float32* inSamples, UInt32 inCount)
{
    Float32 thePeak = 0.0f;
    vDSP_maxmgv(inSamples, 1, &thePeak, inCount);
    return thePeak;
}

// Copies `inFrames` frames between a buffer and the ring at `inSampleTime`,
// wrapping around the ring's end, stamping each frame written.
static void ring_copy(Float64 inSampleTime, UInt32 inFrames, UInt32 inChannels, Float32* ioBuffer, bool inToRing)
{
    UInt64 theStart = (UInt64)inSampleTime % kRingFrames;
    UInt32 theFirst = inFrames;
    if (theStart + theFirst > kRingFrames)
    {
        theFirst = (UInt32)(kRingFrames - theStart);
    }
    UInt32 theSecond = inFrames - theFirst;
    size_t theFrameBytes = (size_t)inChannels * kBytesPerSample;
    Float32* theRingStart = gRing + theStart * inChannels;
    if (inToRing)
    {
        memcpy(theRingStart, ioBuffer, theFirst * theFrameBytes);
        memcpy(gRing, ioBuffer + (size_t)theFirst * inChannels, theSecond * theFrameBytes);
        UInt64 theStamp = stamp_for((UInt64)inSampleTime);
        for (UInt32 f = 0; f < inFrames; f++)
        {
            gRingStamps[(theStart + f) % kRingFrames] = theStamp + f;
        }
    }
    else
    {
        memcpy(ioBuffer, theRingStart, theFirst * theFrameBytes);
        memcpy(ioBuffer + (size_t)theFirst * inChannels, gRing, theSecond * theFrameBytes);
    }
}

// The `inLanes` lanes for sample time `inTime`, to add onto: cleared first if
// they still hold another time's audio (the first write this cycle, or a lap
// ago). Only ever called from the output's IO thread.
static Float32* lanes_for_write(UInt64 inTime, UInt32 inLanes)
{
    UInt64 theIndex = inTime % kRingFrames;
    Float32* theLanes = gLanes + theIndex * inLanes;
    UInt64 theStamp = stamp_for(inTime);
    if (gLaneStamps[theIndex] != theStamp)
    {
        memset(theLanes, 0, (size_t)inLanes * kBytesPerSample);
        gLaneStamps[theIndex] = theStamp;
    }
    return theLanes;
}

// Moves a routed app's first `inWidth` channels onto its lanes at
// `inSampleTime`, and clears them from the buffer; the rest are left for the
// mix. Added, not copied: several processes of one app share them.
static void lanes_move(Float64 inSampleTime, UInt32 inFrames, UInt32 inChannels, Float32* ioBuffer, UInt32 inLane, UInt32 inWidth)
{
    for (UInt32 f = 0; f < inFrames; f++)
    {
        Float32* theLanes = lanes_for_write((UInt64)inSampleTime + f, lane_count(inChannels)) + inLane;
        Float32* theSource = ioBuffer + (size_t)f * inChannels;
        for (UInt32 c = 0; c < inWidth; c++)
        {
            theLanes[c] += theSource[c];
            theSource[c] = 0.0f;
        }
    }
}

// How many of a client's channels a route of `inWidth` lanes from `inLane`
// carries: no more than it has, nor than the lanes there are from there.
static UInt32 carried_width(SInt32 inLane, UInt32 inWidth, UInt32 inChannels)
{
    UInt32 theLanes = lane_count(inChannels);
    if (inLane < 0 || (UInt32)inLane >= theLanes)
    {
        return 0;
    }
    UInt32 theWidth = inWidth < inChannels ? inWidth : inChannels;
    return theWidth < theLanes - (UInt32)inLane ? theWidth : theLanes - (UInt32)inLane;
}

// Moves one block of a client between the mix and its lanes. It ramps from
// where it is toward where it's wanted (`inWidth` lanes from `inLane`, or -1
// for the mix) over kRouteRampMs, and only takes other lanes, or another
// number of them, once it's fully back in the mix. Channels past the ones its
// lanes carry stay in the mix throughout, untouched.
static void route_block(struct Client* ioClient, SInt32 inLane, UInt32 inWidth, Float64 inSampleTime, UInt32 inFrames, UInt32 inChannels, Float32* ioBuffer)
{
    bool theSame = inLane == ioClient->ioLane && carried_width(inLane, inWidth, inChannels) == carried_width(inLane, ioClient->ioWidth, inChannels);
    if (theSame || ioClient->ioGain <= 0.0f)
    {
        ioClient->ioLane = inLane;
        ioClient->ioWidth = inWidth;
        theSame = true;
    }
    SInt32 theLane = ioClient->ioLane;
    if (theLane < 0)
    {
        return;
    }
    Float32 theTarget = theSame ? 1.0f : 0.0f;
    Float32 theGain = ioClient->ioGain;
    UInt32 theWidth = carried_width(theLane, ioClient->ioWidth, inChannels);
    UInt32 theLanes = lane_count(inChannels);

    // Settled on the lanes: every channel they carry goes there whole.
    if (theGain >= 1.0f && theTarget >= 1.0f)
    {
        if (theWidth > 0)
        {
            lanes_move(inSampleTime, inFrames, inChannels, ioBuffer, (UInt32)theLane, theWidth);
        }
        return;
    }

    Float32 theStep = 1.0f / ((Float32)kRouteRampMs / 1000.0f * (Float32)gSampleRate);
    for (UInt32 f = 0; f < inFrames; f++)
    {
        if (theGain < theTarget)
        {
            theGain = theGain + theStep < theTarget ? theGain + theStep : theTarget;
        }
        else if (theGain > theTarget)
        {
            theGain = theGain - theStep > theTarget ? theGain - theStep : theTarget;
        }
        Float32* theFrame = ioBuffer + (size_t)f * inChannels;
        if (theWidth > 0)
        {
            Float32* theFrameLanes = lanes_for_write((UInt64)inSampleTime + f, theLanes) + theLane;
            for (UInt32 c = 0; c < theWidth; c++)
            {
                theFrameLanes[c] += theFrame[c] * theGain;
                theFrame[c] *= 1.0f - theGain;
            }
        }
    }
    ioClient->ioGain = theGain;
    if (theGain <= 0.0f)
    {
        // Back in the mix: free to take a new route next block.
        ioClient->ioLane = -1;
    }
}

// Reads the loopback at `inSampleTime`: each frame's main channels from the
// ring and then its lanes, each silence where nothing wrote this time. With
// `inSilent`, all of it is silence. Reading changes nothing.
static void loopback_read(Float64 inSampleTime, UInt32 inFrames, UInt32 inMain, Float32* outBuffer, bool inSilent)
{
    UInt32 theLanes = lane_count(inMain);
    UInt32 theStride = inMain + theLanes;
    for (UInt32 f = 0; f < inFrames; f++)
    {
        UInt64 theTime = (UInt64)inSampleTime + f;
        UInt64 theFrame = theTime % kRingFrames;
        Float32* theOut = outBuffer + (size_t)f * theStride;
        if (inSilent)
        {
            memset(theOut, 0, (size_t)theStride * kBytesPerSample);
            continue;
        }
        UInt64 theStamp = stamp_for(theTime);
        if (gRingStamps[theFrame] == theStamp)
        {
            memcpy(theOut, gRing + theFrame * inMain, (size_t)inMain * kBytesPerSample);
        }
        else
        {
            memset(theOut, 0, (size_t)inMain * kBytesPerSample);
        }
        if (gLaneStamps[theFrame] == theStamp)
        {
            memcpy(theOut + inMain, gLanes + theFrame * theLanes, (size_t)theLanes * kBytesPerSample);
        }
        else
        {
            memset(theOut + inMain, 0, (size_t)theLanes * kBytesPerSample);
        }
    }
}

static OSStatus ReQ_DoIOOperation(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, AudioObjectID inStreamObjectID, UInt32 inClientID, UInt32 inOperationID, UInt32 inIOBufferFrameSize, const AudioServerPlugInIOCycleInfo* inIOCycleInfo, void* ioMainBuffer, void* ioSecondaryBuffer)
{
#pragma unused(inStreamObjectID, ioSecondaryBuffer)
    if (inDriver != gDriverRef || !is_device(inDeviceObjectID))
    {
        return kAudioHardwareBadObjectError;
    }
    if (inIOBufferFrameSize > kRingFrames || ioMainBuffer == NULL)
    {
        return kAudioHardwareIllegalOperationError;
    }
    // The device's main channels; the loopback also carries the lanes.
    UInt32 theChannels = device_main_channels(inDeviceObjectID);
    UInt32 theSamples = inIOBufferFrameSize * device_channels(inDeviceObjectID);
    Float32* theBuffer = (Float32*)ioMainBuffer;
#if DEBUG
    UInt32 theBit = operation_bit(inOperationID);
    if ((atomic_fetch_or(&gSeenOperations, theBit) & theBit) == 0)
    {
        DebugMsg("first IO operation %u on device %u: %u frames x %u channels", (unsigned)inOperationID, (unsigned)inDeviceObjectID, (unsigned)inIOBufferFrameSize, (unsigned)theChannels);
    }
#endif

    switch (inOperationID)
    {
        case kAudioServerPlugInIOOperationProcessOutput:
        {
            // One app's audio, before the mix: note how loud it is, and which
            // channels it uses.
            struct Client* theClient = find_client(inClientID);
            if (theClient != NULL)
            {
                Float32 thePeak = block_peak(theBuffer, theSamples);
                raise_channels(theClient->loudChannels, thePeak, theBuffer, inIOBufferFrameSize, theChannels);
                raise_peak(&theClient->peakBits, thePeak);
                // A routed app goes onto its lanes instead of the mix, as many
                // channels as they carry, but only while something reads them:
                // with Re-Q gone, it's heard as normal.
                SInt32 theLane = atomic_load_explicit(&theClient->lane, memory_order_acquire);
                if (atomic_load_explicit(&gLoopbackIORunning, memory_order_relaxed) == 0)
                {
                    theLane = -1;
                }
                route_block(theClient, theLane, atomic_load_explicit(&theClient->width, memory_order_relaxed), inIOCycleInfo->mOutputTime.mSampleTime, inIOBufferFrameSize, theChannels, theBuffer);
            }
            break;
        }
        case kAudioServerPlugInIOOperationWriteMix:
        {
            // Everything playing to "Re-Q", into the ring.
            raise_peak(&gPeakBits, block_peak(theBuffer, theSamples));
            ring_copy(inIOCycleInfo->mOutputTime.mSampleTime, inIOBufferFrameSize, theChannels, theBuffer, true);
            atomic_store_explicit(&gLastOutputSampleTime, inIOCycleInfo->mOutputTime.mSampleTime + inIOBufferFrameSize, memory_order_release);
            break;
        }
        case kAudioServerPlugInIOOperationReadInput:
        {
            // What was written for this stretch of time, or silence when
            // nothing has written it.
            Float64 theWritten = atomic_load_explicit(&gLastOutputSampleTime, memory_order_acquire);
            bool theSilent = atomic_load_explicit(&gOutputIORunning, memory_order_relaxed) == 0 || theWritten - inIOBufferFrameSize < inIOCycleInfo->mInputTime.mSampleTime;
            loopback_read(inIOCycleInfo->mInputTime.mSampleTime, inIOBufferFrameSize, theChannels, theBuffer, theSilent);
            break;
        }
    }
    return 0;
}

static OSStatus ReQ_EndIOOperation(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID, UInt32 inOperationID, UInt32 inIOBufferFrameSize, const AudioServerPlugInIOCycleInfo* inIOCycleInfo)
{
#pragma unused(inClientID, inOperationID, inIOBufferFrameSize, inIOCycleInfo)
    return (inDriver == gDriverRef && is_device(inDeviceObjectID)) ? 0 : kAudioHardwareBadObjectError;
}
