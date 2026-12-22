/*
    ReQDriverTests.c

    Runs the driver in this process, with a stand-in for the host: apps are
    added, routed and played through the plug-in's own interface, and what
    comes out is read back from the loopback. Run with `make test`.
*/

#include "../src/ReQDriver.c"

#include <stdio.h>
#include <stdlib.h>

#define kFrames 512
#define kApps 2
// Blocks for a ramp to finish at 48 kHz, and to go out and back in.
#define kRampBlocks 4
#define kMoveBlocks (2 * kRampBlocks + 1)

static int gFailures = 0;
static const char* gTest = "";

#define CHECK(inCondition, inFormat, ...) \
    do \
    { \
        if (!(inCondition)) \
        { \
            gFailures++; \
            printf("FAIL %s, line %d: " inFormat "\n", gTest, __LINE__, ##__VA_ARGS__); \
        } \
    } while (0)

//==================================================================================================
#pragma mark Host

static _Atomic UInt32 gAppsNotified = 0;

static OSStatus host_properties_changed(AudioServerPlugInHostRef inHost, AudioObjectID inObjectID, UInt32 inCount, const AudioObjectPropertyAddress* inAddresses)
{
    for (UInt32 i = 0; i < inCount; i++)
    {
        if (inObjectID == kObjectID_Device && inAddresses[i].mSelector == kReQProperty_AppsAudible)
        {
            atomic_fetch_add(&gAppsNotified, 1);
        }
    }
    return 0;
}

static OSStatus host_copy(AudioServerPlugInHostRef inHost, CFStringRef inKey, CFPropertyListRef* outData)
{
    *outData = NULL;
    return 0;
}

static OSStatus host_write(AudioServerPlugInHostRef inHost, CFStringRef inKey, CFPropertyListRef inData)
{
    return 0;
}

static OSStatus host_delete(AudioServerPlugInHostRef inHost, CFStringRef inKey)
{
    return 0;
}

static OSStatus host_request(AudioServerPlugInHostRef inHost, AudioObjectID inDevice, UInt64 inAction, void* inInfo)
{
    return 0;
}

static const AudioServerPlugInHostInterface gTestHost = {host_properties_changed, host_copy, host_write, host_delete, host_request};

//==================================================================================================
#pragma mark Playing

static UInt32 gWidth = 0;    // the output's channels
static UInt64 gTime = 0;     // the next block's sample time
static Float32* gApp[kApps]; // each app's block: filled by a test, spent by play()
static Float32* gMix = NULL;
static Float32* gRead = NULL;

static UInt32 client_id(UInt32 inApp)
{
    return 10 + inApp;
}

static AudioServerPlugInClientInfo client_info(UInt32 inApp)
{
    return (AudioServerPlugInClientInfo){.mClientID = client_id(inApp), .mProcessID = (pid_t)(100 + inApp), .mIsNativeEndian = true, .mBundleID = CFSTR("test.app")};
}

static void add_app(UInt32 inApp)
{
    AudioServerPlugInClientInfo theInfo = client_info(inApp);
    gInterface.AddDeviceClient(gDriverRef, kObjectID_Device, &theInfo);
    gInterface.StartIO(gDriverRef, kObjectID_Device, client_id(inApp));
}

static void remove_app(UInt32 inApp)
{
    AudioServerPlugInClientInfo theInfo = client_info(inApp);
    gInterface.StopIO(gDriverRef, kObjectID_Device, client_id(inApp));
    gInterface.RemoveDeviceClient(gDriverRef, kObjectID_Device, &theInfo);
}

// Routes the first `inApps` apps, as one app's processes, to `inWidth` lanes
// from `inLane`; none with a width of 0.
static void route(UInt32 inApps, SInt32 inLane, SInt32 inWidth)
{
    CFMutableArrayRef theList = CFArrayCreateMutable(NULL, 0, &kCFTypeArrayCallBacks);
    if (inWidth > 0)
    {
        CFMutableArrayRef thePids = CFArrayCreateMutable(NULL, 0, &kCFTypeArrayCallBacks);
        for (UInt32 i = 0; i < inApps; i++)
        {
            SInt32 thePid = client_info(i).mProcessID;
            CFNumberRef theNumber = CFNumberCreate(NULL, kCFNumberSInt32Type, &thePid);
            CFArrayAppendValue(thePids, theNumber);
            CFRelease(theNumber);
        }
        CFNumberRef theLane = CFNumberCreate(NULL, kCFNumberSInt32Type, &inLane);
        CFNumberRef theWidth = CFNumberCreate(NULL, kCFNumberSInt32Type, &inWidth);
        const void* theKeys[] = {CFSTR("pids"), CFSTR("lane"), CFSTR("width")};
        const void* theValues[] = {thePids, theLane, theWidth};
        CFDictionaryRef theRoute = CFDictionaryCreate(NULL, theKeys, theValues, 3, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
        CFArrayAppendValue(theList, theRoute);
        CFRelease(theRoute);
        CFRelease(theWidth);
        CFRelease(theLane);
        CFRelease(thePids);
    }
    AudioObjectPropertyAddress theAddress = {kReQProperty_Routes, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
    CFPropertyListRef theData = theList;
    OSStatus theError = gInterface.SetPropertyData(gDriverRef, kObjectID_Device, 0, &theAddress, 0, NULL, sizeof(theData), &theData);
    CHECK(theError == 0, "route {%d, %d} refused: %d", (int)inLane, (int)inWidth, (int)theError);
    CFRelease(theList);
}

// Starts a test: `inApps` apps playing to an output `inChannels` wide, with
// the loopback being read and nothing routed.
static void begin(const char* inTest, UInt32 inChannels, UInt32 inApps)
{
    gTest = inTest;
    gWidth = inChannels;
    gRequestedSampleRate = 48000.0;
    gRequestedChannels = inChannels;
    gInterface.PerformDeviceConfigurationChange(gDriverRef, kObjectID_Device, kChangeAction_Format, NULL);
    gInterface.PerformDeviceConfigurationChange(gDriverRef, kObjectID_Loopback, kChangeAction_Format, NULL);
    CHECK(gChannels == inChannels && gLoopbackChannels == inChannels, "the output isn't %u wide", (unsigned)inChannels);
    route(0, 0, 0);
    gInterface.StartIO(gDriverRef, kObjectID_Loopback, 1);
    for (UInt32 i = 0; i < inApps; i++)
    {
        add_app(i);
        memset(gApp[i], 0, sizeof(Float32) * kFrames * kMaxChannels);
    }
}

static void end(UInt32 inApps)
{
    for (UInt32 i = 0; i < inApps; i++)
    {
        remove_app(i);
    }
    gInterface.StopIO(gDriverRef, kObjectID_Loopback, 1);
}

// What an app plays on a channel in the routing tests: steady, and different
// on each, so a channel in the wrong place shows.
static Float32 level(UInt32 inApp, UInt32 inChannel)
{
    return (Float32)(inChannel + 1) * (inApp == 0 ? 0.01f : 0.001f);
}

static void fill(UInt32 inApp)
{
    for (UInt32 f = 0; f < kFrames; f++)
    {
        for (UInt32 c = 0; c < gWidth; c++)
        {
            gApp[inApp][f * gWidth + c] = level(inApp, c);
        }
    }
}

// One IO cycle: every app's block, the mix of what they leave, and the
// loopback reading it back into gRead.
static void play(UInt32 inApps)
{
    AudioServerPlugInIOCycleInfo theCycle;
    memset(&theCycle, 0, sizeof(theCycle));
    theCycle.mOutputTime.mSampleTime = (Float64)gTime;
    theCycle.mInputTime.mSampleTime = (Float64)gTime;
    memset(gMix, 0, sizeof(Float32) * kFrames * kMaxChannels);
    for (UInt32 i = 0; i < inApps; i++)
    {
        gInterface.DoIOOperation(gDriverRef, kObjectID_Device, kObjectID_Stream_Output, client_id(i), kAudioServerPlugInIOOperationProcessOutput, kFrames, &theCycle, gApp[i], NULL);
        vDSP_vadd(gMix, 1, gApp[i], 1, gMix, 1, kFrames * gWidth);
    }
    gInterface.DoIOOperation(gDriverRef, kObjectID_Device, kObjectID_Stream_Output, 0, kAudioServerPlugInIOOperationWriteMix, kFrames, &theCycle, gMix, NULL);
    gInterface.DoIOOperation(gDriverRef, kObjectID_Loopback, kObjectID_Stream_Input, 1, kAudioServerPlugInIOOperationReadInput, kFrames, &theCycle, gRead, NULL);
    gTime += kFrames;
}

static void play_filled(UInt32 inApps, UInt32 inBlocks)
{
    for (UInt32 b = 0; b < inBlocks; b++)
    {
        for (UInt32 i = 0; i < inApps; i++)
        {
            fill(i);
        }
        play(inApps);
    }
}

static Float32 main_at(UInt32 inFrame, UInt32 inChannel)
{
    return gRead[inFrame * (gWidth + lane_count(gWidth)) + inChannel];
}

static Float32 lane_at(UInt32 inFrame, UInt32 inLane)
{
    return main_at(inFrame, gWidth + inLane);
}

static bool near(Float32 inA, Float32 inB)
{
    return fabsf(inA - inB) < 1e-5f;
}

// Checks the block just read is settled: the first `inCarried` channels of
// every app on the lanes from `inLane` and the rest in the mix, all at full
// level, and nothing anywhere else.
static void check_settled(UInt32 inApps, UInt32 inLane, UInt32 inCarried)
{
    UInt32 theWrong = 0;
    for (UInt32 f = 0; f < kFrames; f++)
    {
        for (UInt32 c = 0; c < gWidth; c++)
        {
            Float32 theLevel = 0.0f;
            for (UInt32 i = 0; i < inApps; i++)
            {
                theLevel += level(i, c);
            }
            theWrong += !near(main_at(f, c), c < inCarried ? 0.0f : theLevel);
            theWrong += c < inCarried && !near(lane_at(f, inLane + c), theLevel);
        }
        for (UInt32 l = 0; l < lane_count(gWidth); l++)
        {
            theWrong += (l < inLane || l >= inLane + inCarried) && lane_at(f, l) != 0.0f;
        }
    }
    CHECK(theWrong == 0, "%u samples aren't settled with %u channels on lane %u", (unsigned)theWrong, (unsigned)inCarried, (unsigned)inLane);
}

// Plays one app for `inBlocks` while its route changes, and checks every
// frame: each channel adds up to its full level over the mix and all the
// lanes, never jumps, and stays wholly in the mix from `inOverflow` up.
// Returns the least share of channel 1 the mix had, and the most.
static void check_moving(UInt32 inBlocks, UInt32 inOverflow, Float32* outLeast, Float32* outMost)
{
    Float32 theStep = 1.0f / (kRouteRampMs / 1000.0f * 48000.0f);
    Float32 theLast = -1.0f;
    UInt32 theLost = 0;
    UInt32 theOverflowMoved = 0;
    UInt32 theJumps = 0;
    *outLeast = 1.0f;
    *outMost = 0.0f;
    for (UInt32 b = 0; b < inBlocks; b++)
    {
        play_filled(1, 1);
        for (UInt32 f = 0; f < kFrames; f++)
        {
            Float32 theTotal = 0.0f;
            Float32 theWanted = 0.0f;
            for (UInt32 c = 0; c < gWidth; c++)
            {
                theTotal += main_at(f, c);
                theWanted += level(0, c);
                theOverflowMoved += c >= inOverflow && !near(main_at(f, c), level(0, c));
            }
            for (UInt32 l = 0; l < lane_count(gWidth); l++)
            {
                theTotal += lane_at(f, l);
            }
            theLost += fabsf(theTotal - theWanted) > 1e-4f;
            Float32 theShare = main_at(f, 0) / level(0, 0);
            theJumps += theLast >= 0.0f && fabsf(theShare - theLast) > 1.5f * theStep;
            theLast = theShare;
            *outLeast = theShare < *outLeast ? theShare : *outLeast;
            *outMost = theShare > *outMost ? theShare : *outMost;
        }
    }
    CHECK(theLost == 0, "%u frames lost or gained sound", (unsigned)theLost);
    CHECK(theOverflowMoved == 0, "%u overflow samples weren't at full level in the mix", (unsigned)theOverflowMoved);
    CHECK(theJumps == 0, "%u jumps", (unsigned)theJumps);
}

//==================================================================================================
#pragma mark Counting

// The channels the app last asked about uses.
static SInt32 gUsed[kMaxChannels];
static UInt32 gUsedCount = 0;

// Takes the timer's next look now, so what's reported is up to date.
static void tick(void)
{
    dispatch_sync(gNotifyQueue, ^{
      audible_tick();
    });
}

// Checks an app's entry lists the channels it uses in order, `inHighest` last.
static void check_used(CFDictionaryRef inEntry, SInt32 inHighest)
{
    CFArrayRef theUsed = CFDictionaryGetValue(inEntry, CFSTR("used"));
    CHECK(theUsed != NULL, "no list of channels");
    gUsedCount = 0;
    SInt32 theLast = 0;
    for (CFIndex i = 0; theUsed != NULL && i < CFArrayGetCount(theUsed); i++)
    {
        SInt32 theChannel = 0;
        CHECK(number_value(CFArrayGetValueAtIndex(theUsed, i), kCFNumberSInt32Type, &theChannel) && theChannel > theLast, "%d after %d", (int)theChannel, (int)theLast);
        theLast = theChannel;
        gUsed[gUsedCount++] = theChannel;
    }
    CHECK(theLast == inHighest, "%d is listed last, not %d", (int)theLast, (int)inHighest);
}

// An app's `channels` as 'ReQA' reports it, or -1 when it has none, leaving
// the ones it lists in gUsed.
static SInt32 reported(UInt32 inApp, bool* outAudible)
{
    AudioObjectPropertyAddress theAddress = {kReQProperty_AppsAudible, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
    CFArrayRef theApps = NULL;
    UInt32 theSize = 0;
    SInt32 theAnswer = -1;
    gInterface.GetPropertyData(gDriverRef, kObjectID_Device, 0, &theAddress, 0, NULL, sizeof(theApps), &theSize, &theApps);
    for (CFIndex i = 0; theApps != NULL && i < CFArrayGetCount(theApps); i++)
    {
        CFDictionaryRef theEntry = CFArrayGetValueAtIndex(theApps, i);
        SInt32 thePid = 0;
        if (number_value(CFDictionaryGetValue(theEntry, CFSTR("pid")), kCFNumberSInt32Type, &thePid) && thePid == client_info(inApp).mProcessID)
        {
            number_value(CFDictionaryGetValue(theEntry, CFSTR("channels")), kCFNumberSInt32Type, &theAnswer);
            CHECK(CFEqual(CFDictionaryGetValue(theEntry, CFSTR("bundle")), CFSTR("test.app")), "wrong bundle");
            check_used(theEntry, theAnswer);
            *outAudible = CFDictionaryGetValue(theEntry, CFSTR("audible")) == kCFBooleanTrue;
        }
    }
    if (theApps != NULL)
    {
        CFRelease(theApps);
    }
    return theAnswer;
}

// Plays one block of app 0 with a single sample of `inLevel` on `inChannel`
// (from 1; 0 for silence), and checks the count then reported, and that a
// change to it was announced.
static void check_count(UInt32 inChannel, Float32 inLevel, SInt32 inWanted)
{
    bool theAudible = false;
    tick();
    SInt32 theBefore = reported(0, &theAudible);
    UInt32 theNotified = atomic_load(&gAppsNotified);
    memset(gApp[0], 0, sizeof(Float32) * kFrames * gWidth);
    if (inChannel > 0)
    {
        gApp[0][(kFrames / 2) * gWidth + inChannel - 1] = inLevel;
    }
    play(1);
    tick();
    SInt32 theCount = reported(0, &theAudible);
    CHECK(theCount == inWanted, "%f on channel %u reports %d, not %d", inLevel, (unsigned)inChannel, (int)theCount, (int)inWanted);
    CHECK(theCount == theBefore || atomic_load(&gAppsNotified) > theNotified, "%d to %d wasn't announced", (int)theBefore, (int)theCount);
    if (fabsf(inLevel) > kAudiblePeak && inChannel > 0)
    {
        CHECK(theAudible, "a loud app isn't audible");
    }
}

static void test_counting(void)
{
    begin("counting", 8, 1);
    check_count(0, 0.0f, 0);
    check_count(5, kAudiblePeak, 0);
    check_count(2, 0.5f, 2);
    check_count(1, 0.5f, 2);
    check_count(5, kAudiblePeak, 2);
    check_count(5, -0.5f, 5);
    check_count(0, 0.0f, 5);

    // Several channels in one block, the highest neither first nor last.
    memset(gApp[0], 0, sizeof(Float32) * kFrames * gWidth);
    gApp[0][0 * gWidth + 5] = 0.5f;
    gApp[0][9 * gWidth + 6] = 0.5f;
    gApp[0][9 * gWidth + 3] = 0.5f;
    gApp[0][20 * gWidth + 2] = 0.5f;
    play(1);
    tick();
    bool theAudible = false;
    CHECK(reported(0, &theAudible) == 7, "the highest of several is %d", (int)reported(0, &theAudible));
    check_count(8, 0.5f, 8);

    // The loopback starting isn't the app starting.
    gInterface.StartIO(gDriverRef, kObjectID_Loopback, client_id(0));
    check_count(1, 0.5f, 8);
    gInterface.StopIO(gDriverRef, kObjectID_Loopback, client_id(0));

    gInterface.StopIO(gDriverRef, kObjectID_Device, client_id(0));
    gInterface.StartIO(gDriverRef, kObjectID_Device, client_id(0));
    check_count(0, 0.0f, 0);
    check_count(3, 0.5f, 3);

    remove_app(0);
    add_app(0);
    check_count(0, 0.0f, 0);
    check_count(1, 0.5f, 1);
    end(1);

    begin("counting at 256", 256, 1);
    check_count(255, 0.5f, 255);
    check_count(256, 0.5f, 256);
    end(1);

    // The count is of what the app plays, wherever it's routed.
    begin("counting while routed", 8, 1);
    route(1, 0, 2);
    play_filled(1, kMoveBlocks);
    tick();
    CHECK(reported(0, &theAudible) == 8, "a routed app reports %d", (int)reported(0, &theAudible));
    end(1);
}

// Checks app 0 is reported to use just `inWanted`.
static void check_uses(UInt32 inCount, const SInt32* inWanted)
{
    bool theAudible = false;
    tick();
    reported(0, &theAudible);
    CHECK(gUsedCount == inCount && memcmp(gUsed, inWanted, inCount * sizeof(SInt32)) == 0, "%u channels are listed, not the %u wanted", (unsigned)gUsedCount, (unsigned)inCount);
}

// Plays a block of app 0 with sound on `inChannels`, counted from 1.
static void play_on(UInt32 inCount, const SInt32* inChannels)
{
    memset(gApp[0], 0, sizeof(Float32) * kFrames * gWidth);
    for (UInt32 i = 0; i < inCount; i++)
    {
        gApp[0][(i * 7 % kFrames) * gWidth + (UInt32)inChannels[i] - 1] = -0.5f;
    }
    play(1);
}

static void set_layout(UInt32 inCount, const AudioChannelLabel* inLabels)
{
    AudioChannelLayout* theLayout = calloc(1, layout_size(inCount));
    theLayout->mChannelLayoutTag = kAudioChannelLayoutTag_UseChannelDescriptions;
    theLayout->mNumberChannelDescriptions = inCount;
    for (UInt32 i = 0; i < inCount; i++)
    {
        theLayout->mChannelDescriptions[i].mChannelLabel = inLabels[i];
    }
    AudioObjectPropertyAddress theAddress = {kAudioDevicePropertyPreferredChannelLayout, kAudioObjectPropertyScopeOutput, kAudioObjectPropertyElementMain};
    OSStatus theError = gInterface.SetPropertyData(gDriverRef, kObjectID_Device, 0, &theAddress, 0, NULL, layout_size(inCount), theLayout);
    CHECK(theError == 0, "layout refused: %d", (int)theError);
    free(theLayout);
}

static void test_listing(void)
{
    // 7.1.4 played to 9.1.6: neither the wide nor the middle roof speakers.
    const SInt32 theRoom[] = {1, 2, 3, 4, 5, 6, 7, 8, 11, 12, 15, 16};
    begin("a list with gaps", 64, 1);
    check_uses(0, NULL);
    play_on(2, theRoom);
    check_uses(2, theRoom);
    play_on(12, theRoom);
    check_uses(12, theRoom);
    play_on(2, theRoom);
    check_uses(12, theRoom);
    end(1);

    const SInt32 theEdges[] = {1, 64, 65, 128, 129, 256};
    begin("a list at 256", 256, 1);
    play_on(6, theEdges);
    check_uses(6, theEdges);
    end(1);

    const AudioChannelLabel theLabels[] = {kAudioChannelLabel_Left, kAudioChannelLabel_Right, kAudioChannelLabel_Center};
    const AudioChannelLabel theOthers[] = {kAudioChannelLabel_Center, kAudioChannelLabel_Left, kAudioChannelLabel_Right};
    const SInt32 theOld[] = {1, 2};
    const SInt32 theNew[] = {2, 3};
    begin("another layout", 8, 1);
    set_layout(3, theLabels);
    gCountFrom = 0;
    play_on(2, theOld);
    check_uses(2, theOld);
    set_layout(3, theLabels);
    check_uses(2, theOld);

    // Still on the old one's channels for a moment.
    set_layout(3, theOthers);
    bool theAudible = false;
    CHECK(reported(0, &theAudible) == 0, "the old layout's channels are still listed");
    play_on(2, theOld);
    check_uses(0, NULL);
    gCountFrom = 0;
    play_on(2, theNew);
    check_uses(2, theNew);
    end(1);
}

static void test_counts_apart(void)
{
    begin("each app's own count", 8, 2);
    gApp[0][1] = 0.5f;
    gApp[1][5] = 0.5f;
    play(2);
    tick();
    bool theAudible = false;
    CHECK(reported(0, &theAudible) == 2 && reported(1, &theAudible) == 6, "%d and %d", (int)reported(0, &theAudible), (int)reported(1, &theAudible));
    end(2);
}

//==================================================================================================
#pragma mark Routing

static void test_overflow(void)
{
    Float32 theLeast = 0.0f;
    Float32 theMost = 0.0f;

    begin("overflow", 8, 1);
    play_filled(1, 1);
    check_settled(1, 0, 0);

    route(1, 4, 2);
    check_moving(kRampBlocks, 2, &theLeast, &theMost);
    CHECK(theLeast == 0.0f && theMost > 0.99f, "ramping in went from %f to %f", theMost, theLeast);
    play_filled(1, 1);
    check_settled(1, 4, 2);

    route(0, 0, 0);
    check_moving(kRampBlocks, 2, &theLeast, &theMost);
    CHECK(theMost == 1.0f, "ramping out only reached %f", theMost);
    play_filled(1, 1);
    check_settled(1, 0, 0);
    end(1);
}

// From one settled route to another, by way of the mix.
static void check_change(const char* inTest, SInt32 inLane, SInt32 inWidth, SInt32 inNewLane, SInt32 inNewWidth)
{
    Float32 theLeast = 0.0f;
    Float32 theMost = 0.0f;
    begin(inTest, 8, 1);
    route(1, inLane, inWidth);
    play_filled(1, kMoveBlocks);
    check_settled(1, (UInt32)inLane, (UInt32)inWidth);
    route(1, inNewLane, inNewWidth);
    check_moving(kMoveBlocks, (UInt32)(inWidth > inNewWidth ? inWidth : inNewWidth), &theLeast, &theMost);
    CHECK(theMost == 1.0f, "changed lanes with only %f in the mix", theMost);
    play_filled(1, 1);
    check_settled(1, (UInt32)inNewLane, (UInt32)inNewWidth);
    end(1);
}

static void test_changes(void)
{
    check_change("another lane", 0, 2, 6, 2);
    check_change("wider on the same lane", 4, 2, 4, 6);
    check_change("narrower on the same lane", 4, 6, 4, 2);
    check_change("another lane and width", 4, 2, 10, 5);

    Float32 theLeast = 0.0f;
    Float32 theMost = 0.0f;
    begin("wider halfway through the ramp in", 8, 1);
    route(1, 0, 2);
    check_moving(2, 2, &theLeast, &theMost);
    route(1, 0, 4);
    check_moving(kMoveBlocks, 4, &theLeast, &theMost);
    play_filled(1, 1);
    check_settled(1, 0, 4);
    end(1);

    begin("the loopback stopping and starting", 8, 1);
    route(1, 0, 2);
    play_filled(1, kMoveBlocks);
    gInterface.StopIO(gDriverRef, kObjectID_Loopback, 1);
    check_moving(kRampBlocks, 2, &theLeast, &theMost);
    CHECK(theMost == 1.0f, "only %f back in the mix", theMost);
    gInterface.StartIO(gDriverRef, kObjectID_Loopback, 1);
    play_filled(1, kMoveBlocks);
    check_settled(1, 0, 2);
    end(1);
}

static void test_wide(void)
{
    Float32 theLeast = 0.0f;
    Float32 theMost = 0.0f;
    begin("as wide as the output", 8, 1);
    route(1, 8, 8);
    check_moving(kRampBlocks, 8, &theLeast, &theMost);
    play_filled(1, 1);
    check_settled(1, 8, 8);

    // Wider still carries the same channels, so nothing moves.
    route(1, 8, 20);
    check_moving(kMoveBlocks, 8, &theLeast, &theMost);
    CHECK(theMost == 0.0f, "went back to the mix for the same channels");
    check_settled(1, 8, 8);
    end(1);

    begin("wider than the output", 2, 1);
    route(1, 2, 6);
    check_moving(kRampBlocks, 2, &theLeast, &theMost);
    play_filled(1, 1);
    check_settled(1, 2, 2);
    end(1);
}

static void test_out_of_range(void)
{
    Float32 theLeast = 0.0f;
    Float32 theMost = 0.0f;

    // Two channels give eight lanes.
    begin("a lane past the last", 2, 1);
    route(1, 8, 2);
    check_moving(kMoveBlocks, 0, &theLeast, &theMost);
    check_settled(1, 0, 0);
    route(1, 254, 2);
    check_moving(kMoveBlocks, 0, &theLeast, &theMost);
    check_settled(1, 0, 0);
    route(1, 0, 2);
    check_moving(kMoveBlocks, 2, &theLeast, &theMost);
    check_settled(1, 0, 2);
    end(1);

    begin("lanes running past the last", 2, 1);
    route(1, 7, 2);
    check_moving(kRampBlocks, 1, &theLeast, &theMost);
    play_filled(1, 1);
    check_settled(1, 7, 1);
    end(1);
}

static void test_processes_add_up(void)
{
    begin("two processes of one app", 8, 2);
    route(2, 3, 2);
    play_filled(2, kMoveBlocks);
    check_settled(2, 3, 2);
    end(2);
}

int main(void)
{
    gMix = calloc(kFrames * kMaxChannels, sizeof(Float32));
    gRead = calloc(kFrames * (kMaxChannels + kMaxLanes), sizeof(Float32));
    for (UInt32 i = 0; i < kApps; i++)
    {
        gApp[i] = calloc(kFrames * kMaxChannels, sizeof(Float32));
    }
    if (gInterface.Initialize(gDriverRef, &gTestHost) != 0)
    {
        printf("The driver didn't initialize\n");
        return 1;
    }

    test_counting();
    test_listing();
    test_counts_apart();
    test_overflow();
    test_changes();
    test_wide();
    test_out_of_range();
    test_processes_add_up();

    printf(gFailures == 0 ? "All tests passed\n" : "%d checks failed\n", gFailures);
    return gFailures == 0 ? 0 : 1;
}
