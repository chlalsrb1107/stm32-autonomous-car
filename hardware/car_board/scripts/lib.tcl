# Helper procs for building the schematic. Coordinates in inches (Capture DB units are 0.01 in).
set ::LOG [open "C:/ebs/09_CarBoard/tools/build.log" a]
proc L {msg} { puts $::LOG $msg; flush $::LOG }
proc libpath {name} {
  switch -- $name { D { return "C:/Cadence/SPB_22.1/tools/capture/library/Discrete.olb" } C { return "C:/Cadence/SPB_22.1/tools/capture/library/Connector.olb" } }
}
# place part, set props, return instance
proc P {lib part x y ref val fp} {
  UnSelectAll
  if {[catch {PlacePart $x $y [libpath $lib] $part "" FALSE} e]} { L "ERR place $ref: $e"; return "" }
  set sel [GetSelectedObjects]
  if {[llength $sel] != 1} { L "ERR select $ref: $sel"; return "" }
  SetProperty "Part Reference" $ref
  if {$val ne ""} { SetProperty "Value" $val }
  if {$fp ne ""} { SetProperty "PCB Footprint" $fp }
  set ::INST($ref) [lindex $sel 0]
  UnSelectAll
  return [lindex $sel 0]
}
# pin table: name -> {hx hy dx dy} in DB units
proc pins {ref} {
  set st [DboState]; set inst $::INST($ref); set out {}
  set it [$inst NewPinsIter $st]; set p [$it NextPin $st]
  while {$p ne "NULL"} {
    set nm [DboTclHelper_sMakeCString]; $p GetPinNumber $nm; set num [DboTclHelper_sGetConstCharPtr $nm]
    set sp [$p GetOffsetStartPoint $st]; set hp [$p GetOffsetHotSpot $st]
    set hx [DboTclHelper_sGetCPointX $hp]; set hy [DboTclHelper_sGetCPointY $hp]
    set dx [expr {$hx - [DboTclHelper_sGetCPointX $sp]}]; set dy [expr {$hy - [DboTclHelper_sGetCPointY $sp]}]
    set len [expr {hypot($dx,$dy)}]; if {$len == 0} {set len 1}
    lappend out $num [list $hx $hy [expr {round($dx/$len)}] [expr {round($dy/$len)}]]
    set p [$it NextPin $st]
  }
  return $out
}
# connect pin to net via stub + alias ; "NC" -> no-connect
proc N {ref pin net {stub 30}} {
  array set pt [pins $ref]
  if {![info exists pt($pin)]} { L "ERR pin $ref.$pin not found (have [array names pt])"; return }
  lassign $pt($pin) hx hy dx dy
  if {$net eq "NC"} { PlaceNoConnect [expr {$hx/100.0}] [expr {$hy/100.0}]; return }
  set ex [expr {$hx + $dx*$stub}]; set ey [expr {$hy + $dy*$stub}]
  PlaceWire [expr {$hx/100.0}] [expr {$hy/100.0}] [expr {$ex/100.0}] [expr {$ey/100.0}]
  set ax [expr {$hx + $dx*$stub*0.6}]; set ay [expr {$hy + $dy*$stub*0.6}]
  if {[catch {PlaceNetAlias [expr {$ax/100.0}] [expr {$ay/100.0}] $net} e]} { L "ERR alias $ref.$pin $net: $e" }
  UnSelectAll
}
proc T {x y txt} { catch {PlaceText $x $y [expr {$x+4}] [expr {$y+0.3}] $txt}; UnSelectAll }
