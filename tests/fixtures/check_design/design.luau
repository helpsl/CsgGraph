-- csg_check --design: a design function a graph calls (=HW(ID))
local D = {}
function D.HW(v)
	return function(name)
		assert(name == "block", "no hardware " .. tostring(name))
		return { type = "MakeBox", dx = 2, dy = 3, dz = 4 }
	end
end
return D
