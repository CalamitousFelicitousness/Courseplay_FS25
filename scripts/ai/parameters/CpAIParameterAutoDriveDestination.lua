--- Selects an AutoDrive destination by name.
--- AutoDrive renumbers its destinations when one is deleted, so the name is saved and synchronized, not the index.
---@class CpAIParameterAutoDriveDestination : AIParameterSettingList
CpAIParameterAutoDriveDestination = CpObject(AIParameterSettingList)
CpAIParameterAutoDriveDestination.NONE = ""

function CpAIParameterAutoDriveDestination:init(data, vehicle, class)
	AIParameterSetting.init(self)
	self:initFromData(data, vehicle, class)
	self.guiParameterType = AIParameterType.SELECTOR
	self.callbacks = data.callbacks
	self.disabledValuesFuncs = data.disabledValuesFuncs
	self.guiElementId = data.uniqueID
	self.textInputAllowed = false
	self.isLoading = false
	self.isSynchronized = false
	self.values = {}
	self.texts = {}
	self.current = 1
	self.previous = 1
	self:setDestinations({})
	self.setupDone = true
end

function CpAIParameterAutoDriveDestination:clone(...)
	return CpAIParameterAutoDriveDestination(self.data, ...)
end

--- Replaces the list with the given destinations and keeps the selected name.
---@param names string[]
function CpAIParameterAutoDriveDestination:setDestinations(names)
	local selected = self.values[self.current] or self.NONE
	self.values = {self.NONE}
	self.texts = {"---"}
	for _, name in ipairs(names) do
		table.insert(self.values, name)
		table.insert(self.texts, name)
	end
	self.current = self:getIxOfName(selected)
end

--- List index of a destination name. A name AutoDrive no longer has is added, so it stays selected
--- and the job validation can report it.
---@param name string
---@return number
function CpAIParameterAutoDriveDestination:getIxOfName(name)
	for i, value in ipairs(self.values) do
		if value == name then
			return i
		end
	end
	table.insert(self.values, name)
	table.insert(self.texts, name)
	return #self.values
end

--- Destinations sorted by distance to the job's field, or to the vehicle without a field position.
function CpAIParameterAutoDriveDestination:refresh()
	local x, z
	local jobParameters = self.class
	if jobParameters and jobParameters.fieldPosition then
		x, z = jobParameters.fieldPosition:getPosition()
	end
	local vehicle = jobParameters and jobParameters.job and jobParameters.job:getVehicle()
	if x == nil and vehicle then
		local vx, _, vz = getWorldTranslation(vehicle.rootNode)
		x, z = vx, vz
	end
	self:setDestinations(CpAutoDrive.getDestinationNames(x, z))
end

function CpAIParameterAutoDriveDestination:setValue(name, noEventSend)
	self:setToIx(self:getIxOfName(name or self.NONE))
	if not noEventSend then
		self:raiseDirtyFlag()
	end
	return false
end

function CpAIParameterAutoDriveDestination:copy(setting)
	self:setValue(setting:getValue(), true)
end

function CpAIParameterAutoDriveDestination:saveToXMLFile(xmlFile, key, usedModNames)
	xmlFile:setString(key .. "#currentValue", self:getValue())
end

function CpAIParameterAutoDriveDestination:loadFromXMLFile(xmlFile, key)
	self.isLoading = true
	self:setValue(xmlFile:getString(key .. "#currentValue", self.NONE), true)
	self.isLoading = false
end

function CpAIParameterAutoDriveDestination:writeStreamInternal(streamId, connection)
	streamWriteString(streamId, self:getValue())
end

function CpAIParameterAutoDriveDestination:readStreamInternal(streamId, connection)
	self:setValue(streamReadString(streamId), true)
end

function CpAIParameterAutoDriveDestination:__tostring()
	return string.format("CpAIParameterAutoDriveDestination(name=%s, value=%s)", self.name, self:getValue())
end
