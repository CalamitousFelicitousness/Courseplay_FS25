--- Client request to the server: AutoDrive drives the vehicle to its start and return point and starts Courseplay there.
---@class CpAutoDriveDriveToFieldEvent
CpAutoDriveDriveToFieldEvent = {}
local CpAutoDriveDriveToFieldEvent_mt = Class(CpAutoDriveDriveToFieldEvent, Event)

InitEventClass(CpAutoDriveDriveToFieldEvent, "CpAutoDriveDriveToFieldEvent")

function CpAutoDriveDriveToFieldEvent.emptyNew()
	return Event.new(CpAutoDriveDriveToFieldEvent_mt)
end

function CpAutoDriveDriveToFieldEvent.new(vehicle, handover, targetName, returnName)
	local self = CpAutoDriveDriveToFieldEvent.emptyNew()
	self.vehicle = vehicle
	self.handover = handover
	self.targetName = targetName
	self.returnName = returnName
	return self
end

function CpAutoDriveDriveToFieldEvent:readStream(streamId, connection)
	self.vehicle = NetworkUtil.readNodeObject(streamId)
	self.handover = streamReadUInt8(streamId)
	self.targetName = streamReadString(streamId)
	self.returnName = streamReadString(streamId)
	self:run(connection)
end

function CpAutoDriveDriveToFieldEvent:writeStream(streamId, connection)
	NetworkUtil.writeNodeObject(streamId, self.vehicle)
	streamWriteUInt8(streamId, self.handover)
	streamWriteString(streamId, self.targetName)
	streamWriteString(streamId, self.returnName)
end

function CpAutoDriveDriveToFieldEvent:run(connection)
	if not connection:getIsServer() and self.vehicle ~= nil then
		CpAutoDrive.driveToField(self.vehicle, self.handover, self.targetName, self.returnName)
	end
end
