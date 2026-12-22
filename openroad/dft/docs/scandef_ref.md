# Scan Chains

[SCANCHAINS numScanChains ; 
[- chainName  
   [+ PARTITION partitionName [MAXBITS maxbits]] 
   [+ COMMONSCANPINS [ ( IN pin )] [( OUT pin ) ] ] 
    + START {fixedInComp | PIN} [outPin] 
   [+ FLOATING  
      {floatingComp [ ( IN pin ) ] [ ( OUT pin ) ] [ ( BITS numBits ) ]} ...] 
   [+ ORDERED  
      {fixedComp [ ( IN pin ) ] [ ( OUT pin ) ] [ ( BITS numBits ) ]} ... 
   ] ...  
    + STOP {fixedOutComp | PIN} [inPin] ] 
;] ... 
END SCANCHAINS]

Defines scan chains in the design. Scan chains are a collection of cells that contain both 
scan-in and scan-out pins. These pins must be defined in the PINS section of the DEF file 
with + USE SCAN.
chainName
Specifies the name of the scan chain. Each statement in the SCANCHAINS section 
describes a single scan chain.
COMMONSCANPINS [( IN pin )] [( OUT pin )]
Specifies the scan-in and scan-out pins for each component that does not have a scan
in and scan-out pin specified. You must specify either common scan-in and scan-out 
pins, or individual scan-in and scan-out pins for each component.
FLOATING {floatingComp [( IN pin )] [( OUT pin )] [( BITS numBits 
)]}
Specifies the floating list. You can have one or zero floating lists. If you specify a floating 
list, it must contain at least one component. 
floatingComp Specifies the component name.
( IN pin ) 
Specifies the scan-in pin. If you do not 
specify a scan-in pin, the router uses the 
pin you specified for the common scan 
pins.
( OUT pin )
Specifies the scan-out pin. If you do not 
specify a scan-out pin, the router uses the 
pin you specified for the common scan 
pins.
BITS numBits Specifies the sequential bit length of any 
chain element. This allows application 
tools that do not have library access to 
determine the sequential bit length 
contribution of any chain element to ensure 
the MAXBITS constraints are not violated 
for chains in a given partition. You can 
specify 0 to indicate when elements are 
nonsequential. 
Default: 1  
Type: Integer
Note: Scan chain reordering commands can use floating components in any order to 
synthesize a scan chain. Floating components cannot be shared with other scan chains 
unless they are in the same PARTITION. Each component should only be used once in 
synthesizing a scan chain.
MAXBITS maxBits 
When specified with chains that include the PARTITION keyword, sets the maximum bit 
length (flip-flop bit count) that the chain can grow to in the partition.  
Default: 0 (tool-specific defaults apply, which is probably the number of bits in each 
chain) 
Type: Integer 
Value: Specify a value that is at least as large as the size of the current chain.
numScanChains
Specifies the number of scan chains to synthesize. 
ORDERED {fixedComp [( IN pin )] [( OUT pin )] [( BITS numBits )]}
Specifies an ordered list. You can specify none or several ordered lists. If you specify an 
ordered list, you must specify at least two fixed components for each ordered list. 
fixedComp
( IN pin ) 
( OUT pin )
Specifies the component name.
Specifies the scan-in pin. If you do not 
specify a scan-in pin, the router uses the 
pin you specified for the common scan 
pins.
Specifies the scan-out pin. If you do not 
specify a scan-out pin, the router uses the 
pin you specified for the common scan 
pins.
BITS numBits Specifies the sequential bit length of any 
chain element. This allows application 
tools that do not have library access to 
determine the sequential bit length 
contribution of any chain element to ensure 
the MAXBITS constraints are not violated 
for chains in a given partition. You can 
specify 0 to indicate when elements are 
nonsequential. 
Default: 1  
Type: Integer
Note: Scan chain reordering commands should synthesize these components in the 
same order that you specify them in the list. Ordered components cannot be shared with 
other scan chains unless they are in the same PARTITION. Each component should only 
be used once in synthesizing a scan chain. 
PARTITION partitionName
Specifies a partition name. This statement allows reordering tools to determine inter
chain compatibility for element swapping (both FLOATING elements and ORDERED 
elements). It associates each chain with a partition group, which determines their 
compatibility for repartitioning by swapping elements between them.  
Chains with matching PARTITION names constitute a swap-compatible group. You can 
change the length of chains included in the same partition (up to the MAXBITS constraint 
on the chain), but you cannot eliminate chains or add new ones; the number of chains in 
the partition is always preserved.
If you do not specify the PARTITION keyword, chains are assumed to be in their own 
single partition, and reordering can be performed only within that chain.