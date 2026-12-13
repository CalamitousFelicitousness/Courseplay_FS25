--- Finds static objects (power poles, posts, trees) standing in or next to a field.
--- A coarse grid of overlap boxes covers the field in a height band above the terrain; coarse cells that hit
--- something are scanned again with a fine grid, and adjacent occupied fine cells form one obstacle.
--- Boxes, unlike rays, cannot pass between thin objects.
---@class FieldObstacleScanner
FieldObstacleScanner = CpObject()

FieldObstacleScanner.coarseCellSize = 4
FieldObstacleScanner.fineCellSize = 0.5
--- Height band above the terrain, skipping ground clutter and overhead lines
FieldObstacleScanner.minHeight = 0.3
FieldObstacleScanner.maxHeight = 2.5
--- Also scan this far outside the field boundary
FieldObstacleScanner.margin = 5
--- Occupied cells at most this far apart are one obstacle (legs and struts of one pole)
FieldObstacleScanner.mergeGap = 1

function FieldObstacleScanner:init()
    self.obstacles = {}
end

function FieldObstacleScanner:info(...)
    CpUtil.info('FieldObstacleScanner: ' .. string.format(...))
end

local function getDistanceToPolygonEdges(polygon, x, z)
    local closest = math.huge
    for i = 1, #polygon do
        local s, e = polygon[i], polygon[i + 1] or polygon[1]
        local dx, dz = e.x - s.x, e.z - s.z
        local lengthSq = dx * dx + dz * dz
        local t = lengthSq > 0 and CpMathUtil.clamp(((x - s.x) * dx + (z - s.z) * dz) / lengthSq, 0, 1) or 0
        local px, pz = s.x + t * dx - x, s.z + t * dz - z
        closest = math.min(closest, px * px + pz * pz)
    end
    return math.sqrt(closest)
end

local function getShapeDescription(id)
    local object = g_currentMission.nodeToObject[id]
    local objectName = object and object.getName and object:getName()
    return string.format('%s (parent %s, group %x%s)', getName(id), getName(getParent(id)),
            getCollisionFilterGroup(id), objectName and (', object ' .. objectName) or '')
end

--- Static shapes, terrain excluded, overlapping a size x size box at x, z in the height band.
function FieldObstacleScanner:findShapes(x, z, size)
    local y = getTerrainHeightAtWorldPos(g_currentMission.terrainRootNode, x, 0, z)
    local halfHeight = (self.maxHeight - self.minHeight) / 2
    self.shapes = {}
    self.queries = self.queries + 1
    overlapBox(x, y + self.minHeight + halfHeight, z, 0, 0, 0, size / 2, halfHeight, size / 2,
            'overlapBoxCallback', self, self.collisionMask, false, false, true, true)
    return self.shapes
end

function FieldObstacleScanner:overlapBoxCallback(transformId)
    if not getHasClassId(transformId, ClassIds.TERRAIN_TRANSFORM_GROUP) then
        table.insert(self.shapes, transformId)
    end
end

--- Grid of fine cells with static shapes in them: occupied[column][row] = shape ids.
function FieldObstacleScanner:findOccupiedCells(polygon, minX, minZ, maxX, maxZ)
    local coarse, fine = self.coarseCellSize, self.fineCellSize
    local reach = self.margin + coarse * 0.71
    local occupied = {}
    local coarseCells, hitCells = 0, 0
    for cx = minX + coarse / 2, maxX, coarse do
        for cz = minZ + coarse / 2, maxZ, coarse do
            if CpMathUtil.isPointInPolygon(polygon, cx, cz) or getDistanceToPolygonEdges(polygon, cx, cz) <= reach then
                coarseCells = coarseCells + 1
                if #self:findShapes(cx, cz, coarse) > 0 then
                    hitCells = hitCells + 1
                    for fx = cx - coarse / 2 + fine / 2, cx + coarse / 2, fine do
                        for fz = cz - coarse / 2 + fine / 2, cz + coarse / 2, fine do
                            local shapes = self:findShapes(fx, fz, fine)
                            if #shapes > 0 then
                                local column, row = math.floor((fx - minX) / fine), math.floor((fz - minZ) / fine)
                                occupied[column] = occupied[column] or {}
                                occupied[column][row] = shapes
                            end
                        end
                    end
                end
            end
        end
    end
    return occupied, coarseCells, hitCells
end

--- Occupied cells within reach cells of each other as one obstacle, with its cell bounds and shapes.
local function groupCells(occupied, reach)
    local groups, visited = {}, {}
    local function visit(column, row, stack)
        visited[column] = visited[column] or {}
        visited[column][row] = true
        table.insert(stack, { column, row })
    end
    for column, rows in pairs(occupied) do
        for row in pairs(rows) do
            if not (visited[column] and visited[column][row]) then
                local group = { cells = 0, shapes = {}, minColumn = column, maxColumn = column, minRow = row, maxRow = row }
                local stack = {}
                visit(column, row, stack)
                while #stack > 0 do
                    local c, r = unpack(table.remove(stack))
                    group.cells = group.cells + 1
                    for _, id in ipairs(occupied[c][r]) do
                        group.shapes[id] = true
                    end
                    group.minColumn, group.maxColumn = math.min(group.minColumn, c), math.max(group.maxColumn, c)
                    group.minRow, group.maxRow = math.min(group.minRow, r), math.max(group.maxRow, r)
                    for dc = -reach, reach do
                        for dr = -reach, reach do
                            local nc, nr = c + dc, r + dr
                            if occupied[nc] and occupied[nc][nr] and not (visited[nc] and visited[nc][nr]) then
                                visit(nc, nr, stack)
                            end
                        end
                    end
                end
                table.insert(groups, group)
            end
        end
    end
    return groups
end

---@param polygon table [{x, y, z}] field boundary
---@param islandPolygons table|nil [[{x, y, z}]] islands the course generator already knows
---@return string summary
function FieldObstacleScanner:scan(polygon, islandPolygons)
    self.collisionMask = CpUtil.getDefaultCollisionFlags()
    self.queries = 0
    local minX, maxX, minZ, maxZ = math.huge, -math.huge, math.huge, -math.huge
    for _, v in ipairs(polygon) do
        minX, maxX = math.min(minX, v.x), math.max(maxX, v.x)
        minZ, maxZ = math.min(minZ, v.z), math.max(maxZ, v.z)
    end
    minX, minZ, maxX, maxZ = minX - self.margin, minZ - self.margin, maxX + self.margin, maxZ + self.margin
    local occupied, coarseCells, hitCells = self:findOccupiedCells(polygon, minX, minZ, maxX, maxZ)
    local fine = self.fineCellSize
    self.polygon = polygon
    self.obstacles = {}
    for _, group in ipairs(groupCells(occupied, math.floor(self.mergeGap / fine) + 1)) do
        local x1, x2 = minX + group.minColumn * fine, minX + (group.maxColumn + 1) * fine
        local z1, z2 = minZ + group.minRow * fine, minZ + (group.maxRow + 1) * fine
        local obstacle = { x = (x1 + x2) / 2, z = (z1 + z2) / 2, width = x2 - x1, length = z2 - z1,
                           area = group.cells * fine * fine, shapes = {} }
        obstacle.isInside = CpMathUtil.isPointInPolygon(polygon, obstacle.x, obstacle.z)
        obstacle.distance = getDistanceToPolygonEdges(polygon, obstacle.x, obstacle.z)
        for _, island in ipairs(islandPolygons or {}) do
            obstacle.isOnIsland = obstacle.isOnIsland or CpMathUtil.isPointInPolygon(island, obstacle.x, obstacle.z)
        end
        for id in pairs(group.shapes) do
            table.insert(obstacle.shapes, id)
        end
        obstacle.label = string.format('%s %.1fx%.1f', getName(obstacle.shapes[1]), obstacle.width, obstacle.length)
        table.insert(self.obstacles, obstacle)
    end
    -- inside the field first, deepest first
    table.sort(self.obstacles, function(a, b)
        if a.isInside ~= b.isInside then
            return a.isInside
        end
        return a.isInside and a.distance > b.distance or (not a.isInside and a.distance < b.distance)
    end)
    local nInside = 0
    for i, o in ipairs(self.obstacles) do
        nInside = nInside + (o.isInside and 1 or 0)
        self:info('%d: %s at %.1f/%.1f, %.1fx%.1f m (%.2f m2), %.1f m from the boundary%s', i,
                o.isInside and 'inside' or 'outside', o.x, o.z, o.width, o.length, o.area, o.distance,
                o.isOnIsland and ', on an island' or '')
        for j = 1, math.min(#o.shapes, 3) do
            self:info('    %s', getShapeDescription(o.shapes[j]))
        end
    end
    local summary = string.format('%d coarse cells (%d with hits), %d overlap boxes, %d obstacles, %d of them inside the field',
            coarseCells, hitCells, self.queries, #self.obstacles, nInside)
    self:info(summary)
    return summary
end

function FieldObstacleScanner:clear()
    self.obstacles = {}
    self.polygon = nil
end

--- Field boundary in green; red boxes inside the field, yellow outside, numbered as in the log.
function FieldObstacleScanner:draw()
    local polygon = self.polygon or {}
    for i, s in ipairs(polygon) do
        local e = polygon[i + 1] or polygon[1]
        local sy = getTerrainHeightAtWorldPos(g_currentMission.terrainRootNode, s.x, 0, s.z)
        local ey = getTerrainHeightAtWorldPos(g_currentMission.terrainRootNode, e.x, 0, e.z)
        DebugUtil.drawDebugLine(s.x, sy + 0.5, s.z, e.x, ey + 0.5, e.z, 0, 1, 0)
    end
    for i, o in ipairs(self.obstacles) do
        local y = getTerrainHeightAtWorldPos(g_currentMission.terrainRootNode, o.x, 0, o.z)
        local g = o.isInside and 0 or 1
        DebugUtil.drawOverlapBox(o.x, y + 1.5, o.z, 0, 0, 0, o.width / 2, 1.5, o.length / 2, 1, g, 0)
        Utils.renderTextAtWorldPosition(o.x, y + 3.5, o.z, string.format('%d: %s', i, o.label),
                getCorrectTextSize(0.012), 0, 1, g, 0, 1)
    end
end

g_fieldObstacleScanner = FieldObstacleScanner()
