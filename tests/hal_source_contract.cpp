// Test actual HAL callbacks without hardware. Does not test coreaudiod synthesis or Siri.
#include "../hal/TGLDmicDriver.cpp"
#include <cassert>
int main() {
    AudioObjectPropertyAddress a={kAudioObjectPropertyControlList,kAudioObjectPropertyScopeGlobal,0};
    UInt32 size=0,used=0;
    AudioObjectID ids[3]={};
    assert(GetPropertyDataSizeImpl(gDriverRef,kObjectID_Device,0,&a,0,nullptr,&size)==0 && size==sizeof(ids));
    assert(GetPropertyDataImpl(gDriverRef,kObjectID_Device,0,&a,0,nullptr,sizeof(ids),&used,ids)==0 && used==sizeof(ids));
    assert(ids[2]==kObjectID_DataSource_Input_Master);
    a.mScope=kAudioObjectPropertyScopeOutput;
    assert(GetPropertyDataSizeImpl(gDriverRef,kObjectID_Device,0,&a,0,nullptr,&size)==0 && size==0);
    a.mScope=kAudioObjectPropertyScopeGlobal;
    UInt32 val=0;
    a.mSelector=kAudioObjectPropertyClass;
    assert(GetPropertyDataImpl(gDriverRef,ids[2],0,&a,0,nullptr,sizeof(val),&used,&val)==0 && val==kAudioDataSourceControlClassID);
    a.mSelector=kAudioControlPropertyScope;
    assert(GetPropertyDataImpl(gDriverRef,ids[2],0,&a,0,nullptr,sizeof(val),&used,&val)==0 && val==kAudioObjectPropertyScopeInput);
    a.mSelector=kAudioSelectorControlPropertyCurrentItem;
    assert(GetPropertyDataImpl(gDriverRef,ids[2],0,&a,0,nullptr,sizeof(val),&used,&val)==0 && val==0x696d6963u);
    assert(SetPropertyData(gDriverRef,ids[2],0,&a,0,nullptr,sizeof(val),&val)==0);
    UInt32 bad=0;
    assert(SetPropertyData(gDriverRef,ids[2],0,&a,0,nullptr,sizeof(bad),&bad)!=0);
    a.mSelector=kAudioSelectorControlPropertyAvailableItems;
    assert(GetPropertyDataImpl(gDriverRef,ids[2],0,&a,0,nullptr,sizeof(val),&used,&val)==0 && val==kInternalMicSource);
    a.mSelector=kAudioSelectorControlPropertyItemName;
    CFStringRef name=nullptr;
    assert(GetPropertyDataSizeImpl(gDriverRef,ids[2],0,&a,sizeof(val),&val,&size)==0 && size==sizeof(name));
    assert(GetPropertyDataImpl(gDriverRef,ids[2],0,&a,sizeof(val),&val,sizeof(name),&used,&name)==0 && CFEqual(name,CFSTR("Internal Microphone")));
    assert(GetPropertyDataImpl(gDriverRef,ids[2],0,&a,sizeof(bad),&bad,sizeof(name),&used,&name)!=0);
    a.mSelector=kAudioObjectPropertyModelName;
    assert(GetPropertyDataImpl(gDriverRef,kObjectID_Device,0,&a,0,nullptr,sizeof(name),&used,&name)==0 && name!=nullptr);

    // Ambient Noise Reduction ('nzca') control contract
    AudioObjectPropertyAddress nr={0x6e7a6361u,kAudioObjectPropertyScopeInput,0};
    Boolean nrSet=false;
    assert(HasPropertyImpl(gDriverRef,kObjectID_Device,0,&nr));
    assert(IsPropertySettableImpl(gDriverRef,kObjectID_Device,0,&nr,&nrSet)==0 && nrSet);
    UInt32 nrVal=1;
    assert(GetPropertyDataImpl(gDriverRef,kObjectID_Device,0,&nr,0,nullptr,sizeof(nrVal),&used,&nrVal)==0 && nrVal==0);
    nrVal=1;
    assert(SetPropertyData(gDriverRef,kObjectID_Device,0,&nr,0,nullptr,sizeof(nrVal),&nrVal)==0);
    assert(GetPropertyDataImpl(gDriverRef,kObjectID_Device,0,&nr,0,nullptr,sizeof(nrVal),&used,&nrVal)==0 && nrVal==1);
    nrVal=0;
    assert(SetPropertyData(gDriverRef,kObjectID_Device,0,&nr,0,nullptr,sizeof(nrVal),&nrVal)==0);

    // Backend status reporting contract
    assert(statusFromStateBits(kTGLDmicStateService) == kBackendOk);
    assert(statusFromStateBits(kTGLDmicStateCsmeMissing | kTGLDmicStateCsmeBackoff) == kBackendCsmeMissing);
    assert(statusFromStateBits(kTGLDmicStateQuarantined | kTGLDmicStateCsmeMissing) == kBackendQuarantined);
    assert(statusFromStateBits(kTGLDmicStateCsmeBackoff) == kBackendBackoff);
    gBackendStatus.store(kBackendCsmeMissing);
    AudioObjectPropertyAddress nameAddr={kAudioObjectPropertyName,kAudioObjectPropertyScopeGlobal,0};
    assert(GetPropertyDataImpl(gDriverRef,kObjectID_Device,0,&nameAddr,0,nullptr,sizeof(name),&used,&name)==0);
    assert(CFEqual(name,CFSTR("Internal Microphone (Unavailable - Shut Down)")));
    gBackendStatus.store(kBackendOk);
    assert(GetPropertyDataImpl(gDriverRef,kObjectID_Device,0,&nameAddr,0,nullptr,sizeof(name),&used,&name)==0);
    assert(CFEqual(name,CFSTR("Internal Microphone")));
    return 0;
}
