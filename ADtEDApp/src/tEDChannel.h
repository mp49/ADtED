
/**
 * \brief tED V4 channel code to subscribe to PVAccess updates (based on ADnED version)
 *
 * \author Matt Pearson
 * \date Sept 2024
 */

#ifndef TEDCHANNEL_H
#define TEDCHANNEL_H

#include <epicsThread.h>
#include <epicsTime.h>
#include <pv/epicsException.h>
#include <pv/createRequest.h>
#include <pv/event.h>
#include <pv/pvData.h>
#include <pv/clientFactory.h>
#include <pv/pvAccess.h>
#include <pv/monitor.h>

class ADtED;

namespace tEDChannel {

  using std::tr1::shared_ptr;
  using namespace epics::pvData;
  using namespace epics::pvAccess;
 
  //Channel connect/disconnect class

  class tEDChannelRequester : public virtual ChannelRequester {

  public:
    
    tEDChannelRequester(std::string &requester_name);
    virtual ~tEDChannelRequester();
    
    void channelCreated(const Status& status, Channel::shared_pointer const & channel);
    void channelStateChange(Channel::shared_pointer const & channel, Channel::ConnectionState connectionState);
    bool waitUntilConnected(double timeOut);
    std::string getRequesterName();
    void message(std::string const & message, MessageType messageType);
    
  private:
    
    std::string m_requesterName;
    Event m_connectEvent;
    
  };
 
  //Channel monitor class

  class tEDMonitorRequester : public virtual MonitorRequester
  {
    
  public:
int first_monitor=0;
    
    tEDMonitorRequester(std::string &requester_name, ADtED *tED, epicsUInt32 channel);
    virtual ~tEDMonitorRequester();
    
    void monitorConnect(Status const & status, MonitorPtr const & monitor, StructureConstPtr const & structure);
    void monitorEvent(MonitorPtr const & monitor);
    void unlisten(MonitorPtr const & monitor);
    bool waitUntilConnected(double timeOut);
    boolean waitUntilDone();
    

    std::string getRequesterName();
    void message(std::string const & message, MessageType messageType);

 private:
    
    Event m_connectEvent;
    std::string m_requesterName;
    ADtED *p_tED;
    Event m_doneEvent;
    epicsUInt32 m_channelID;

  };


 
}

#endif //TEDCHANNEL_H





