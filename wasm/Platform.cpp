// What OpenCASCADE asks of an operating system and is still called here, where there is none: signals are never caught
// (a fault stops the module, and the page sees it), there is no stack to print, and there are no files (a boolean
// can write what it was given to one, to debug it: only if it is told to, which nothing here does).

#include <OSD.hxx>
#include <OSD_File.hxx>
#include <OSD_Path.hxx>
#include <Standard.hxx>

OSD_SignalMode OSD::SignalMode() { return OSD_SignalMode_AsIs; }
Standard_Integer OSD::SignalStackTraceLength() { return 0; }
void OSD::SetSignalStackTraceLength(Standard_Integer) {}
void OSD::SetSignal(OSD_SignalMode, Standard_Boolean) {}
void OSD::SetThreadLocalSignal(OSD_SignalMode, Standard_Boolean) {}
void OSD::SetFloatingSignal(Standard_Boolean) {}
Standard_Boolean OSD::ToCatchFloatingSignals() { return Standard_False; }
void OSD::ControlBreak() {}

OSD_Path::OSD_Path() : myUNCFlag(Standard_False), mySysDep(OSD_Default) {}
OSD_Path::OSD_Path(const TCollection_AsciiString& name, const OSD_SysType) : myName(name), myUNCFlag(Standard_False), mySysDep(OSD_Default) {}
void OSD_Path::SystemName(TCollection_AsciiString& name, const OSD_SysType) const { name = myName; }
OSD_File::OSD_File(const OSD_Path& name)
    : OSD_FileNode(name), myFileChannel(-1), myFILE(nullptr), myIO(0), myLock(OSD_NoLock), myMode(OSD_ReadOnly), ImperativeFlag(Standard_False) {}
OSD_File::~OSD_File() {}

Standard_Boolean Standard::StackTrace(char*, int, int, void*, int) { return Standard_False; }
