#include <windows.h>
// (after it)
#include <cfgmgr32.h>
#include <devguid.h>
#include <initguid.h>
#include <devpkey.h>
#include <setupapi.h>

#include <cwctype>
#include <string>
#include <vector>

#include "radio_link.h"

namespace kp::pilot {

namespace {
std::string utf8(const std::wstring &w) {
  const int n = WideCharToMultiByte(CP_UTF8, 0, w.data(), static_cast<int>(w.size()), nullptr, 0, nullptr, nullptr);
  std::string s(static_cast<size_t>(std::max(n, 0)), '\0');
  WideCharToMultiByte(CP_UTF8, 0, w.data(), static_cast<int>(w.size()), s.data(), n, nullptr, nullptr);
  return s;
}
std::wstring wide(const std::string &s) {
  const int n = MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), nullptr, 0);
  std::wstring w(static_cast<size_t>(std::max(n, 0)), L'\0');
  MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), w.data(), n);
  return w;
}

// What the device itself says that it is (its USB product string), not what Windows calls it
std::string says(DEVINST node) {
  wchar_t text[256] = {};
  DEVPROPTYPE type = 0;
  ULONG n = sizeof text - sizeof(wchar_t);
  if (CM_Get_DevNode_PropertyW(node, &DEVPKEY_Device_BusReportedDeviceDesc, &type, reinterpret_cast<BYTE *>(text), &n, 0) != CR_SUCCESS ||
      type != DEVPROP_TYPE_STRING)
    return "";
  return utf8(text);
}
bool same_usb(DEVINST node) {  // (a hub has a name of its own, which says nothing here)
  wchar_t id[256] = {};
  if (CM_Get_Device_IDW(node, id, 255, 0) != CR_SUCCESS) return false;
  for (wchar_t &c : id) c = static_cast<wchar_t>(std::towupper(c));
  return std::wcsstr(id, L"VID_0483&PID_5740") != nullptr;
}

class Port final : public SerialPort {
public:
  explicit Port(HANDLE h) : _h(h) {
    _in.hEvent = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    _out.hEvent = CreateEventW(nullptr, TRUE, FALSE, nullptr);
  }
  ~Port() override {
    CancelIoEx(_h, nullptr);
    DWORD n = 0;
    if (_writing) GetOverlappedResult(_h, &_out, &n, TRUE);
    CloseHandle(_h);
    CloseHandle(_in.hEvent), CloseHandle(_out.hEvent);
  }
  std::string account() const override {
    return "Windows was given " + std::to_string(_given) + " bytes and says it sent " + std::to_string(_sent) + ", " +
           std::to_string(_dropped) + " lines not taken" + (_error ? ", last error " + std::to_string(_error) : "");
  }
  int read(char *into, int most) override {
    DWORD errors = 0;
    COMSTAT st{};
    if (!ClearCommError(_h, &errors, &st)) return -1;
    if (!st.cbInQue) return 0;
    DWORD n = 0;
    ResetEvent(_in.hEvent);
    if (!ReadFile(_h, into, std::min<DWORD>(static_cast<DWORD>(most), st.cbInQue), &n, &_in)) {
      if (GetLastError() != ERROR_IO_PENDING) return -1;
      if (!GetOverlappedResult(_h, &_in, &n, TRUE)) return -1;  // (what is asked for is there already)
    }
    return static_cast<int>(n);
  }
  bool write(const char *data, int n) override {
    // The one before may still be on its way, to a radio that takes nothing: then this one is dropped
    if (_writing) {
      DWORD done = 0;
      if (!GetOverlappedResult(_h, &_out, &done, FALSE)) {
        if (const DWORD e = GetLastError(); e != ERROR_IO_INCOMPLETE) return _error = e, _writing = false;
        _dropped++;
        if (++_stuck > 100) return _error = ERROR_IO_INCOMPLETE, false;
        return true;
      }
      _writing = false, _sent += done;
    }
    _stuck = 0;
    _line.assign(data, static_cast<size_t>(n));
    ResetEvent(_out.hEvent);
    DWORD done = 0;
    _given += static_cast<unsigned>(n);
    if (WriteFile(_h, _line.data(), static_cast<DWORD>(n), &done, &_out)) return _sent += done, true;
    if (const DWORD e = GetLastError(); e != ERROR_IO_PENDING) return _error = e, false;
    return _writing = true;
  }

private:
  HANDLE _h;
  OVERLAPPED _in{}, _out{};
  bool _writing = false;
  int _stuck = 0;
  unsigned long long _given = 0, _sent = 0, _dropped = 0;
  DWORD _error = 0;
  std::string _line;
};
}  // namespace

std::vector<PocketPort> pocket_ports() {
  std::vector<PocketPort> out;
  const HDEVINFO set = SetupDiGetClassDevsW(nullptr, L"USB", nullptr, DIGCF_PRESENT | DIGCF_ALLCLASSES);
  if (set == INVALID_HANDLE_VALUE) return out;
  SP_DEVINFO_DATA d{};
  d.cbSize = sizeof d;
  for (DWORD i = 0; SetupDiEnumDeviceInfo(set, i, &d); i++) {
    wchar_t id[256] = {};
    if (!SetupDiGetDeviceInstanceIdW(set, &d, id, 255, nullptr)) continue;
    std::wstring s = id;
    for (wchar_t &c : s) c = static_cast<wchar_t>(std::towupper(c));
    if (s.find(L"VID_0483&PID_5740") == std::wstring::npos) continue;  // the radio's serial port (EdgeTX usbd_desc.c)
    wchar_t name[64] = {};
    if (const HKEY k = SetupDiOpenDevRegKey(set, &d, DICS_FLAG_GLOBAL, 0, DIREG_DEV, KEY_READ); k != INVALID_HANDLE_VALUE) {
      DWORD n = sizeof name - sizeof(wchar_t), type = 0;
      if (RegQueryValueExW(k, L"PortName", nullptr, &type, reinterpret_cast<BYTE *>(name), &n) != ERROR_SUCCESS || type != REG_SZ)
        name[0] = 0;
      RegCloseKey(k);
    }
    // (a device with a problem has no port, though it may have had one)
    wchar_t service[64] = {};
    SetupDiGetDeviceRegistryPropertyW(set, &d, SPDRP_SERVICE, nullptr, reinterpret_cast<BYTE *>(service), sizeof service - 2, nullptr);
    const bool composite = _wcsicmp(service, L"usbccgp") == 0;  // the whole of it: its port is a device of its own
    if (composite) continue;
    std::vector<std::string> names = {says(d.DevInst)};
    DEVINST whole = 0;
    if (CM_Get_Parent(&whole, d.DevInst, 0) == CR_SUCCESS && same_usb(whole)) names.push_back(says(whole));
    const std::string all = names.size() > 1 && !names[1].empty() ? names[1] + (names[0].empty() ? "" : ", " + names[0]) : names[0];
    out.push_back({name[0] && service[0] ? utf8(name) : "", whose_port(names), all});
  }
  SetupDiDestroyDeviceInfoList(set);
  // one that works speaks for all
  bool any = false;
  for (const PocketPort &p : out) any |= !p.name.empty() && p.whose != Whose::Other;
  if (any) std::erase_if(out, [](const PocketPort &p) { return p.name.empty(); });
  return out;
}

std::unique_ptr<SerialPort> open_port(const std::string &name) {
  const HANDLE h = CreateFileW((L"\\\\.\\" + wide(name)).c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING,
                               FILE_FLAG_OVERLAPPED, nullptr);
  if (h == INVALID_HANDLE_VALUE) return nullptr;
  DCB dcb{};
  dcb.DCBlength = sizeof dcb;
  if (GetCommState(h, &dcb)) {
    dcb.BaudRate = CBR_115200, dcb.ByteSize = 8, dcb.Parity = NOPARITY, dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE, dcb.fOutxCtsFlow = dcb.fOutxDsrFlow = FALSE, dcb.fDtrControl = DTR_CONTROL_ENABLE;
    dcb.fRtsControl = RTS_CONTROL_ENABLE, dcb.fOutX = dcb.fInX = FALSE, dcb.fAbortOnError = FALSE;
    SetCommState(h, &dcb);
  }
  COMMTIMEOUTS t{};
  t.ReadIntervalTimeout = MAXDWORD;  // a read has what is there
  SetCommTimeouts(h, &t);
  SetupComm(h, 4096, 4096);
  PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);
  return std::make_unique<Port>(h);
}

std::string pocket_card() {
  const DWORD drives = GetLogicalDrives();
  const UINT mode = SetErrorMode(SEM_FAILCRITICALERRORS);  // (no box for a card reader without a card)
  std::string found;
  for (int i = 2; i < 26 && found.empty(); i++) {
    if (!(drives & (1u << i))) continue;
    const std::wstring root = std::wstring(1, static_cast<wchar_t>(L'A' + i)) + L":\\";
    if (GetDriveTypeW(root.c_str()) != DRIVE_REMOVABLE) continue;
    const auto folder = [&](const wchar_t *n) {
      const DWORD a = GetFileAttributesW((root + n).c_str());
      return a != INVALID_FILE_ATTRIBUTES && (a & FILE_ATTRIBUTE_DIRECTORY);
    };
    if (folder(L"RADIO") && folder(L"MODELS")) found = utf8(root);
  }
  SetErrorMode(mode);
  return found;
}

}  // namespace kp::pilot
