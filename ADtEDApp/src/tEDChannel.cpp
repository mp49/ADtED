
#include <iostream>
#include <string>
#include <stdexcept>
#include "dirent.h"
#include <sys/types.h>
#include <syscall.h> 

//Epics headers
#include <epicsTime.h>
#include <epicsThread.h>
#include <epicsExport.h>
#include <epicsString.h>
#include <iocsh.h>
#include <drvSup.h>
#include <registryFunction.h>

#include "ADtED.h"
#include "tEDChannel.h"

namespace tEDChannel {

  using std::cout;
  using std::cerr;
  using std::endl;
  using std::string;

  using std::tr1::shared_ptr;
  using namespace epics::pvData;
  using namespace epics::pvAccess;

  //ChannelRequester

  tEDChannelRequester::tEDChannelRequester(std::string &requester_name) : ChannelRequester(), m_requesterName(requester_name)
  {
    cout << "tEDChannelRequester constructor." << endl;
    cout << " m_requesterName: " << m_requesterName << endl;
  }

  tEDChannelRequester::~tEDChannelRequester() 
  {
    cout << "tEDChannelRequester destructor." << endl;
  }

  void tEDChannelRequester::channelCreated(const Status& status, Channel::shared_pointer const & channel)
  {
    cout << channel->getChannelName() << " created, " << status << endl;
  }

  void tEDChannelRequester::channelStateChange(Channel::shared_pointer const & channel, Channel::ConnectionState connectionState)
  {
    cout << channel->getChannelName() << " state: "
         << Channel::ConnectionStateNames[connectionState]
         << " (" << connectionState << ")" << endl;
    if (connectionState == Channel::CONNECTED) {
      m_connectEvent.signal();
    }
  }
  
  bool tEDChannelRequester::waitUntilConnected(double timeOut) 
  {
    cout << "Waiting for connection." << endl;
    return m_connectEvent.wait(timeOut);
  }
 
  string tEDChannelRequester::getRequesterName()
  {   
    return m_requesterName; 
  }
 
  void tEDChannelRequester::message(string const &message, MessageType messageType)
  {
    cout << getMessageTypeName(messageType) << ": "
         << m_requesterName << " "
         << message << endl;
  }

  //MonitorRequester
  
  tEDMonitorRequester::tEDMonitorRequester(std::string &requester_name, ADtED *tED, epicsUInt32 channelID) : 
    MonitorRequester(), m_requesterName(requester_name), p_tED(tED), m_channelID(channelID)
  {
    cout << "tEDMonitorRequester constructor." << endl;
    cout << " m_requesterName: " << m_requesterName << endl;
    //cout << "p_tED: " << std::hex << p_tED << std::dec << endl;
    cout << " m_channeID: " << m_channelID << endl;
  }

  tEDMonitorRequester::~tEDMonitorRequester() 
  {
    cout << "tEDMonitorRequester destructor." << endl;
  }

  void tEDMonitorRequester::monitorConnect(Status const & status, MonitorPtr const & monitor, StructureConstPtr const & structure)
  {
    cout << "Monitor connects, " << status << endl;
    if (status.isSuccess()) {
      PVStructurePtr pvStructure = getPVDataCreate()->createPVStructure(structure);
      shared_ptr<PVInt> value = pvStructure->getSubField<epics::pvData::PVInt>("timeStamp.userTag");
      if (!value) {
        return;
      }
      m_connectEvent.signal();
    }
  }

  bool tEDMonitorRequester::waitUntilConnected(double timeOut) 
  {
    cout << "Waiting for monitor." << endl;
    return m_connectEvent.wait(timeOut);
  }

  void tEDMonitorRequester::monitorEvent(MonitorPtr const & monitor)
  {
    if(first_monitor==0)
    printf("Monitor start Timestamp: %d\n",(int)time(NULL));
    first_monitor=1;
    shared_ptr<MonitorElement> update;
    while ((update = monitor->poll())) {
      p_tED->eventHandler(update->pvStructurePtr, m_channelID);
      try {
        monitor->release(update);
      } catch (std::exception &e) {
        cerr << "tEDMonitorRequester::monitorEvent. " << endl;
        cerr << "   m_channelID: " << m_channelID << endl; 
        cerr << "   Exception caught from monitor->release(update): " << endl;
        cerr << e.what() << endl;
      }
    }
    if(first_monitor==0)
    printf("Monitor end Timestamp: %d\n",(int)time(NULL));
  }
  
  boolean tEDMonitorRequester::waitUntilDone()
  {
    return m_doneEvent.wait();
  }

  void tEDMonitorRequester::unlisten(MonitorPtr const & monitor)
  {
    cout << "Monitor unlistens" << endl;
  }

  string tEDMonitorRequester::getRequesterName()
  {   
    return m_requesterName; 
  }
 
  void tEDMonitorRequester::message(string const &message, MessageType messageType)
  {
    cout << getMessageTypeName(messageType) << ": "
         << m_requesterName << " "
         << message << endl;
  }


} // namespace tEDChannel
