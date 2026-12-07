#ifndef GARAGE_DOOR_PASSWORD_REMOTE_TRANSPORT_BOUNDARY_H
#define GARAGE_DOOR_PASSWORD_REMOTE_TRANSPORT_BOUNDARY_H

// Keep this helper independent of Arduino and RemoteXY concrete types so its
// boundary semantics can be regression-tested with a fake transport.
template <typename StreamType, typename GuiType>
constexpr void resetPasswordRemoteTransportBoundary(
    StreamType* stream, GuiType* gui, bool rawConnected) {
  if (stream != nullptr) {
    stream->resetForLinkBoundary(rawConnected);
  }

  if (gui == nullptr) return;

  auto* thread = gui->threads;
  while (thread != nullptr) {
    thread->connect_flag = 0u;
    if (thread->wire != nullptr && stream != nullptr) {
      // CRemoteXYWire::begin() resets the protocol receive index and parser
      // state while retaining the thread's package listener.
      thread->wire->begin(stream);
    }
    thread = thread->next;
  }
  gui->appConnectFlag = 0u;
}

#endif
