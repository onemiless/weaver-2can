(()=>{
  const send=value=>Promise.resolve(new Response(JSON.stringify(value),{status:200,headers:{'Content-Type':'application/json'}}));
  const query=new URLSearchParams(location.search),requestedModel=Number(query.get('previewModel'));
  const model=[2,3,4,5].includes(requestedModel)?requestedModel:2;
  const topology=Number(query.get('previewTopology'))===3?3:2;
  const turn=topology===3?0:model===4&&Number(query.get('previewTurn'))!==1?2:1;
  let ap=['OFF','AUTOSTEER','NOA'].includes(query.get('previewAp'))?query.get('previewAp'):'NOA';
  let dasState={OFF:0,AUTOSTEER:3,NOA:5}[ap],apActive=ap!=='OFF',noaActive=ap==='NOA';
  const topologyName={2:'Body + Chassis',3:'Party + Chassis'}[topology];
  const canA=topology===2?'BODY':'PARTY',canB='CHASSIS';
  const modeHBusReady=topology===3,canADetectedRoleName=canA,canBDetectedRoleName=canB;
  const detection={canADetectedRole:topology===2?2:1,canBDetectedRole:3,canADetectedRoleName,canBDetectedRoleName,modeHBusReady,modeHBusMismatchReason:modeHBusReady?'NONE':'CAN_A_BODY'};
  window.__t2PreviewState={model,topology,turn,ap};
  const driverMonitoring={enabled:true,supported:true,active:apActive};
  const visionControl={requestDisabled:false,bus:0,supported:true,bodySupported:topology===2,busSupported:true,busSelectorVisible:true,labEnabled:true,apActive,apFresh:true,stockValid:true,stockBit:1,rxAgeMs:24,rxCount:1240,gateOpen:false,txOk:0,txFail:0,state:'OFF'};
  const country={countrySupported:true,countryMode:0,countryGateOpen:false};
  const nag={enabled:false,ignoreApState:false,pauseAtZeroSpeed:false,mode:7,humanVariant:1,hoRatePct:50,burstMs:300,pauseMs:2000,targetId:0x488,apStateId:0x399,steeringId:0x370,torque:[]};
  const nagStats={torque:0.03,ho:0,injNm:apActive?-0.22:0,injHo:apActive?1:0,rx:90222,txOk:89687,txFail:0,lastTxAgeMs:apActive?15:13900,maxTxGapMs:40,apActive,canAState:1,dasStateValid:true,dasState,dasAgeMs:15,sessionTxOk:18697,lastSkip:'NONE',lastSkipAgeMs:999999,vehicleSpeedValid:true,vehicleSpeedKph:71.2,vehicleSpeedFresh:true,stoppedGate:false,stopCarrierActive:false,humanPhase:apActive?'PEAK':'WAIT',humanMotion:'DRIVING',humanEventType:'HUMAN',humanEventCount:31,humanDirection:-1,humanOutputNm:apActive?-0.22:0,humanCarrier:false,humanSessionAgeMs:18500};
  const profile={ok:true,nvsError:false,profile:model,topology,turn,topologyName,canA,canB,...detection,chassisFeaturesReady:true,nagTorqueSupported:modeHBusReady,bodyControlsSupported:topology===2,preheatSupported:false};
  const features={lab:true,preheatSupported:false};
  const homeFast={nag:{torque:.03,apActive,canAState:1},ap:{noaActive,dasStateValid:true,dasState,displayStateValid:true,displayState:dasState,canReinitializing:false},summon:{canState:1,canStateName:'RUNNING'},cantraffic:{mcpTrafficSeen:true,mcpTrafficOnline:true,mcpTrafficAgeMs:18,twaiTrafficSeen:true,twaiTrafficOnline:true,twaiTrafficAgeMs:22}};
  window.__t2PreviewSetAp=next=>{
    if(!['OFF','AUTOSTEER','NOA'].includes(next))return;
    ap=next;dasState={OFF:0,AUTOSTEER:3,NOA:5}[ap];apActive=ap!=='OFF';noaActive=ap==='NOA';
    window.__t2PreviewState.ap=ap;
    Object.assign(nagStats,{apActive,dasState,injNm:apActive?-0.22:0,injHo:apActive?1:0,lastTxAgeMs:apActive?15:13900,humanPhase:apActive?'PEAK':'WAIT',humanOutputNm:apActive?-0.22:0});
    driverMonitoring.active=driverMonitoring.enabled&&apActive;
    Object.assign(visionControl,{apActive,gateOpen:visionControl.requestDisabled&&apActive,state:!visionControl.requestDisabled?'OFF':apActive?'READY':'WAIT_AP'});
    homeFast.nag.apActive=apActive;
    Object.assign(homeFast.ap,{noaActive,dasState,displayState:dasState});
  };
  window.fetch=async(input,init={})=>{
    const raw=typeof input==='string'?input:input.url;
    const u=new URL(raw,location.href);
    if(u.pathname==='/api/profile/status')return send(profile);
    if(u.pathname==='/api/features/status')return send(features);
    if(u.pathname==='/api/wifi/status')return send({ok:true,ssid:'T2CAN-DEMO',ip:'192.168.4.1',passwordIsDefault:false,clients:[{mac:'A4:C3:F0:12:34:56',ip:'192.168.4.2',rssi:-48}]});
    if(u.pathname==='/api/country/stats')return send(country);
    if(u.pathname==='/api/country/update'){country.countryMode=Number(u.searchParams.get('mode'));return send(country);}
    if(u.pathname==='/api/nag/config')return send(nag);
    if(u.pathname==='/api/driver-monitoring/config'){
      if(u.searchParams.has('enabled'))driverMonitoring.enabled=u.searchParams.get('enabled')==='1';
      driverMonitoring.active=driverMonitoring.enabled&&apActive;
      return send(driverMonitoring);
    }
    if(u.pathname==='/api/vision-control/stats')return send(visionControl);
    if(u.pathname==='/api/vision-control/update'){
      if(u.searchParams.has('disabled'))visionControl.requestDisabled=u.searchParams.get('disabled')==='1';
      if(u.searchParams.has('bus'))visionControl.bus=Number(u.searchParams.get('bus'))===1?1:0;
      visionControl.gateOpen=visionControl.requestDisabled&&apActive;
      visionControl.state=!visionControl.requestDisabled?'OFF':apActive?'READY':'WAIT_AP';
      return send(visionControl);
    }
    if(u.pathname==='/api/nag/stats')return send({...nagStats,...detection,apState:dasState});
    if(u.pathname==='/api/nag/update'){
      if(u.searchParams.has('ignoreApState'))nag.ignoreApState=u.searchParams.get('ignoreApState')==='1';
      if(u.searchParams.has('enabled'))nag.enabled=u.searchParams.get('enabled')==='1';
      if(u.searchParams.has('pauseAtZeroSpeed'))nag.pauseAtZeroSpeed=u.searchParams.get('pauseAtZeroSpeed')==='1';
      return send(nag);
    }
    if(u.pathname==='/api/nag/mode'){nag.mode=Number(u.searchParams.get('m'));return send(nag);}
    if(u.pathname==='/api/snapshot'){
      const groups=u.searchParams.get('groups');
      if(groups==='home-fast')return send({fast:homeFast});
      if(groups==='lab-lite')return send({alc:{gearName:'D',alcValid:true,alcRaw:apActive?8:0,alcAgeMs:10,lane239Valid:true,lane239AgeMs:14,leftLaneExists:1,leftLineUsageRaw:2,leftForkRaw:0,rightLaneExists:1,rightLineUsageRaw:2,rightForkRaw:0},dmsNag:driverMonitoring});
      if(groups==='settings-lite')return send({system:{fwVersion:'3.27.0'}});
      if(groups==='system')return send({system:{fwVersion:'3.27.0'}});
      return send({});
    }
    return send({ok:true});
  };
})();
